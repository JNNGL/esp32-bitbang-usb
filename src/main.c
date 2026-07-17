#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "soc/gpio_reg.h"
#include "soc/gpio_periph.h"
#include "soc/io_mux_reg.h"
#include "soc/gpio_struct.h"
#include "esp_intr_alloc.h"

#define DP_PIN 18
#define DM_PIN 19

typedef struct {
    uint8_t p_setup;
    uint8_t data_ch;
    uint8_t resp_buf[64];
    uint8_t resp_len;
    uint8_t resp_off;
} usb_state_t;

usb_state_t usb_state = {};

uint8_t recv_buf[1024];
volatile uint32_t recv_idx = 0;

uint8_t tx_buf[32];

typedef struct {
    uint16_t length;
    uint16_t offset;
} __attribute__((packed)) usb_pckt_desc_t;

usb_pckt_desc_t pckt_buf[16];
volatile uint32_t pckt_idx = 0;

static inline uint8_t usb_crc5(uint16_t data) {
    uint8_t crc = 0x1F;
    for (uint32_t i = 0; i < 11; i++) {
        uint8_t b = (data ^ crc) & 1;
        data >>= 1; crc >>= 1;
        if (b) crc ^= 0x14;
    }
    return crc ^ 0x1F;
}

static inline uint16_t usb_crc16(uint8_t* data, uint32_t len) {
    uint16_t crc = 0xFFFF;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint32_t bit = 0; bit < 8; bit++) {
            if (crc & 1) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

static inline void IRAM_ATTR usb_mode_tx() {
    GPIO.enable_w1ts = (1u << DM_PIN) | (1u << DP_PIN);
    PIN_INPUT_DISABLE(GPIO_PIN_MUX_REG[DP_PIN]);
    PIN_INPUT_DISABLE(GPIO_PIN_MUX_REG[DM_PIN]);
}

static inline void IRAM_ATTR usb_mode_rx() {
    PIN_INPUT_ENABLE(GPIO_PIN_MUX_REG[DP_PIN]);
    PIN_INPUT_ENABLE(GPIO_PIN_MUX_REG[DM_PIN]);
    GPIO.enable_w1tc = (1u << DM_PIN) | (1u << DP_PIN);
}

static inline void IRAM_ATTR usb_set_j() {
    GPIO.out_w1ts = (1u << DM_PIN);
    GPIO.out_w1tc = (1u << DP_PIN);
}

static inline void IRAM_ATTR usb_set_k() {
    GPIO.out_w1ts = (1u << DP_PIN);
    GPIO.out_w1tc = (1u << DM_PIN);
}

static inline void IRAM_ATTR usb_set_se0() {
    GPIO.out_w1tc = (1u << DM_PIN) | (1u << DP_PIN);
}

void IRAM_ATTR usb_send_packet(uint32_t tx_size) {
    asm volatile("memw");

    portDISABLE_INTERRUPTS();

    usb_mode_tx();

    register uint32_t cycle = esp_cpu_get_cycle_count() + 160;
#define WAIT() while (esp_cpu_get_cycle_count() < cycle); cycle += 160;

    usb_set_k(); WAIT();
    usb_set_j(); WAIT();
    usb_set_k(); WAIT();
    usb_set_j(); WAIT();
    usb_set_k(); WAIT();
    usb_set_j(); WAIT();
    usb_set_k(); WAIT();
    usb_set_k();

    register uint8_t k = 1;
    register uint32_t ones = 0;

#define FLIP() do { \
    ones = 0; k ^= 1; WAIT(); \
    GPIO.out_w1ts = (1u << DM_PIN) >> k; \
    GPIO.out_w1tc = (1u << DP_PIN) << k; \
} while (0)

    for (uint32_t i = 0; i < tx_size; i++) {
        uint8_t byte = tx_buf[i];
        for (uint32_t j = 0; j < 8; j++) {
            if (byte & 1) {
                WAIT();

                if (++ones == 6) {
                    FLIP();
                }
            } else {
                FLIP();
            }
            byte >>= 1;
        }
    }

    WAIT();
    usb_set_se0();
    WAIT();
    WAIT();

    usb_mode_rx();

    portENABLE_INTERRUPTS();

    // esp_rom_printf("> %X\n", tx_buf[0]);
}

static inline void usb_init_isr() {
    gpio_config_t io_cfg = {
        .intr_type = GPIO_INTR_ANYEDGE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << DM_PIN),
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
    };
    gpio_config(&io_cfg);

    ESP_ERROR_CHECK(esp_intr_alloc(
        ETS_GPIO_INTR_SOURCE,
        ESP_INTR_FLAG_LEVEL5 | ESP_INTR_FLAG_IRAM,
        NULL, NULL, NULL
    ));
}

typedef struct {
    union {
        struct {
            uint16_t addr : 7;
            uint16_t endp : 4;
            uint16_t crc5 : 5;
        };
        uint16_t data;
    };
    uint8_t crc_ok;
} usb_token_t;

typedef struct {
    uint8_t bm_request_type;
    uint8_t b_request;
    uint16_t w_value;
    uint16_t w_index;
    uint16_t w_length;
} __attribute__((packed)) usb_setup_t;

typedef struct {
    uint8_t length;
    uint8_t desc_type;
    uint16_t bcd_usb;
    uint8_t dev_class;
    uint8_t dev_subclass;
    uint8_t dev_protocol;
    uint8_t max_packet_size;
    uint16_t id_vendor;
    uint16_t id_product;
    uint16_t bcd_device;
    uint8_t i_manufacturer;
    uint8_t i_product;
    uint8_t i_serial_number;
    uint8_t num_configs;
} __attribute__((packed)) usb_device_desc_t;

typedef struct {
    uint8_t length;
    uint8_t desc_type;
    uint16_t total_len;
    uint8_t num_intf;
    uint8_t conf_val;
    uint8_t i_config;
    uint8_t attributes;
    uint8_t max_power;
} __attribute__((packed)) usb_config_desc_t;

typedef struct {
    uint8_t length;
    uint8_t desc_type;
    uint8_t intf_num;
    uint8_t alt_settings;
    uint8_t num_endp;
    uint8_t intf_class;
    uint8_t intf_subclass;
    uint8_t intf_protocol;
    uint8_t i_interface;
} __attribute__((packed)) usb_intf_desc_t;

typedef struct {
    uint8_t length;
    uint8_t desc_type;
    uint16_t bcd_hid;
    uint8_t country;
    uint8_t num_desc;
    uint8_t c_desc_type;
    uint16_t c_desc_len;
} __attribute__((packed)) usb_hid_desc_t;

typedef struct {
    uint8_t length;
    uint8_t desc_type;
    uint8_t endp_addr;
    uint8_t attributes;
    uint16_t max_packet_size;
    uint8_t interval;
} __attribute__((packed)) usb_endp_desc_t;

static inline void IRAM_ATTR usb_send_handshake_ack() {
    tx_buf[0] = 0b11010010;
    usb_send_packet(1);
}

static inline void IRAM_ATTR usb_send_handshake_nack() {
    tx_buf[0] = 0b01011010;
    usb_send_packet(1);
}

static inline void IRAM_ATTR usb_send_data(uint8_t* data, uint32_t len) {
    tx_buf[0] = usb_state.data_ch ? 0b01001011 : 0b11000011;
    for (uint32_t i = 0; i < len; i++) {
        tx_buf[i + 1] = data[i];
    }
    uint16_t crc = usb_crc16(data, len) ^ 0xFFFF;
    tx_buf[len + 1] = crc & 0xFF;
    tx_buf[len + 2] = crc >> 8;
    usb_send_packet(len + 3);
    usb_state.data_ch ^= 1;
}

static inline usb_token_t IRAM_ATTR usb_decode_token(uint8_t* data) {
    usb_token_t token;
    token.data = ((uint16_t) data[1] << 8) | data[0];
    
    uint8_t crc = usb_crc5(token.data & 0x7FF);
    token.crc_ok = !!(crc == token.crc5);

    return token;
}

void IRAM_ATTR usb_process_setup(uint8_t* data, uint32_t len) {
    usb_token_t token = usb_decode_token(data);
    if (!token.crc_ok) {
        return;
    }

    usb_state.p_setup = 1;
}

void IRAM_ATTR usb_process_setup_data(usb_setup_t setup) {
    if (setup.bm_request_type == 0b00000000) {
        if (setup.b_request == 5) { // set address
            // nothing
            return;
        } else if (setup.b_request == 9) { // set configuration
            // nothing
            return;
        }
    } else if (setup.bm_request_type == 0b10000000) {
        if (setup.b_request == 6) { // get descriptor
            if (setup.w_value == 0x0100) { // device
                usb_state.resp_len = setup.w_length;
                usb_device_desc_t* desc = (usb_device_desc_t*) usb_state.resp_buf;
                desc->length = 18;
                desc->desc_type = 1;
                desc->bcd_usb = 0x0110;
                desc->dev_class = 0;
                desc->dev_subclass = 0;
                desc->dev_protocol = 0;
                desc->max_packet_size = 8;
                desc->id_vendor = 0x05DF;
                desc->id_product = 0x1488;
                desc->bcd_device = 0x0100;
                desc->i_manufacturer = 0;
                desc->i_product = 0;
                desc->i_serial_number = 0;
                desc->num_configs = 1;
                return;
            } else if (setup.w_value == 0x0200) { // configuration
                usb_state.resp_len = setup.w_length;

                void* ptr = usb_state.resp_buf;
                
                usb_config_desc_t* conf = (usb_config_desc_t*) ptr;
                conf->length = 9;
                conf->desc_type = 2;
                conf->total_len = sizeof(usb_config_desc_t) + sizeof(usb_intf_desc_t) + sizeof(usb_hid_desc_t) + sizeof(usb_endp_desc_t);
                conf->num_intf = 1;
                conf->conf_val = 1;
                conf->i_config = 0;
                conf->attributes = 192;
                conf->max_power = 0;
                ptr += sizeof(usb_config_desc_t);

                usb_intf_desc_t* intf = (usb_intf_desc_t*) ptr;
                intf->length = 9;
                intf->desc_type = 4;
                intf->intf_num = 0;
                intf->alt_settings = 0;
                intf->num_endp = 1;
                intf->intf_class = 3;
                intf->intf_subclass = 1;
                intf->intf_protocol = 1;
                intf->i_interface = 0;
                ptr += sizeof(usb_intf_desc_t);

                usb_hid_desc_t* hid = (usb_hid_desc_t*) ptr;
                hid->length = 9;
                hid->desc_type = 0x21;
                hid->bcd_hid = 0x0101;
                hid->country = 0;
                hid->num_desc = 1;
                hid->c_desc_type = 0x22;
                hid->c_desc_len = 63;
                ptr += sizeof(usb_hid_desc_t);

                usb_endp_desc_t* endp = (usb_endp_desc_t*) ptr;
                endp->length = 7;
                endp->desc_type = 5;
                endp->endp_addr = 0x81;
                endp->attributes = 3;
                endp->max_packet_size = 8;
                endp->interval = 10;

                if (usb_state.resp_len > conf->total_len) {
                    usb_state.resp_len = conf->total_len;
                }

                return;
            }
        }
    } else if (setup.bm_request_type == 0b10000001) {
        if (setup.b_request == 6) { // get descriptor
            if (setup.w_value == 0x2200) { // report descriptor
                uint32_t i = 0;
                usb_state.resp_len = setup.w_length;
                if (usb_state.resp_len > 63) usb_state.resp_len = 63;
                usb_state.resp_buf[i++] = 0x05;
                usb_state.resp_buf[i++] = 0x01;
                usb_state.resp_buf[i++] = 0x09;
                usb_state.resp_buf[i++] = 0x06;
                usb_state.resp_buf[i++] = 0xA1;
                usb_state.resp_buf[i++] = 0x01;
                usb_state.resp_buf[i++] = 0x05;
                usb_state.resp_buf[i++] = 0x07;
                usb_state.resp_buf[i++] = 0x19;
                usb_state.resp_buf[i++] = 0xE0;
                usb_state.resp_buf[i++] = 0x29;
                usb_state.resp_buf[i++] = 0xE7;
                usb_state.resp_buf[i++] = 0x15;
                usb_state.resp_buf[i++] = 0x00;
                usb_state.resp_buf[i++] = 0x25;
                usb_state.resp_buf[i++] = 0x01;
                usb_state.resp_buf[i++] = 0x75;
                usb_state.resp_buf[i++] = 0x01;
                usb_state.resp_buf[i++] = 0x95;
                usb_state.resp_buf[i++] = 0x08;
                usb_state.resp_buf[i++] = 0x81;
                usb_state.resp_buf[i++] = 0x02;
                usb_state.resp_buf[i++] = 0x95;
                usb_state.resp_buf[i++] = 0x01;
                usb_state.resp_buf[i++] = 0x75;
                usb_state.resp_buf[i++] = 0x08;
                usb_state.resp_buf[i++] = 0x81;
                usb_state.resp_buf[i++] = 0x01;
                usb_state.resp_buf[i++] = 0x95;
                usb_state.resp_buf[i++] = 0x05;
                usb_state.resp_buf[i++] = 0x75;
                usb_state.resp_buf[i++] = 0x01;
                usb_state.resp_buf[i++] = 0x05;
                usb_state.resp_buf[i++] = 0x08;
                usb_state.resp_buf[i++] = 0x19;
                usb_state.resp_buf[i++] = 0x01;
                usb_state.resp_buf[i++] = 0x29;
                usb_state.resp_buf[i++] = 0x05;
                usb_state.resp_buf[i++] = 0x91;
                usb_state.resp_buf[i++] = 0x02;
                usb_state.resp_buf[i++] = 0x95;
                usb_state.resp_buf[i++] = 0x01;
                usb_state.resp_buf[i++] = 0x75;
                usb_state.resp_buf[i++] = 0x03;
                usb_state.resp_buf[i++] = 0x91;
                usb_state.resp_buf[i++] = 0x01;
                usb_state.resp_buf[i++] = 0x95;
                usb_state.resp_buf[i++] = 0x06;
                usb_state.resp_buf[i++] = 0x75;
                usb_state.resp_buf[i++] = 0x08;
                usb_state.resp_buf[i++] = 0x15;
                usb_state.resp_buf[i++] = 0x00;
                usb_state.resp_buf[i++] = 0x25;
                usb_state.resp_buf[i++] = 0x65;
                usb_state.resp_buf[i++] = 0x05;
                usb_state.resp_buf[i++] = 0x07;
                usb_state.resp_buf[i++] = 0x19;
                usb_state.resp_buf[i++] = 0x00;
                usb_state.resp_buf[i++] = 0x29;
                usb_state.resp_buf[i++] = 0x65;
                usb_state.resp_buf[i++] = 0x81;
                usb_state.resp_buf[i++] = 0x00;
                usb_state.resp_buf[i++] = 0xC0;
                return;
            }
        }
    } else if (setup.bm_request_type == 0b00100001) {
        if (setup.b_request == 10 || setup.b_request == 11) {
            // nothing
            return;
        }
    }
    // esp_rom_printf("r %u %u\n", setup.bm_request_type, setup.b_request);
}

void IRAM_ATTR usb_process_data(uint8_t ch, uint8_t* data, uint32_t len) {
    usb_state.data_ch = ch;

    if (usb_crc16(data, len) != 0xB001) {
        return;
    }

    usb_state.resp_off = 0;
    usb_state.resp_len = 0;

    if (usb_state.p_setup) {
        usb_setup_t setup = *(usb_setup_t*) data;
        usb_process_setup_data(setup);
    }

    usb_state.data_ch ^= 1;

    usb_send_handshake_ack();
}

volatile uint32_t test = 0;
volatile uint32_t timer = 0;
const char* msg = "hello world\n";

static inline uint8_t map_char(uint8_t c) {
    if (c >= 'a' && c <= 'z') {
        return c - 'a' + 4;
    } else if (c == ' ') {
        return 0x2C;
    } else if (c == ',') {
        return 0x36;
    } else if (c == '\n') {
        return 0x28;
    }
    return 0;
}

void IRAM_ATTR usb_process_in(uint8_t* data, uint32_t len) {
    usb_token_t token = usb_decode_token(data);
    if (!token.crc_ok) {
        return;
    }

    if (usb_state.p_setup) {
        uint32_t size = usb_state.resp_len - usb_state.resp_off;
        if (size > 8) {
            size = 8;
        }

        usb_send_data(usb_state.resp_buf + usb_state.resp_off, size);
    } else {
        if (msg[test / 2] == 0 || timer < 200) {
            timer++;
            if (timer > 400) {
                timer = 200;
                test = 0;
            }
            usb_send_handshake_nack();
        } else {
            usb_state.resp_buf[0] = 0;
            usb_state.resp_buf[1] = 0;
            usb_state.resp_buf[2] = 0;
            usb_state.resp_buf[3] = 0;
            usb_state.resp_buf[4] = 0;
            usb_state.resp_buf[5] = 0;
            usb_state.resp_buf[6] = 0;
            usb_state.resp_buf[7] = 0;
            if (!(test & 1)) {
                usb_state.resp_buf[2] = map_char(msg[test / 2]);
            }
            usb_send_data(usb_state.resp_buf, 8);
            test++;
        }
    }
}

void IRAM_ATTR usb_process_ack() {
    if (usb_state.p_setup) {
        uint32_t size = usb_state.resp_len - usb_state.resp_off;
        if (size > 8) {
            size = 8;
        }

        usb_state.resp_off += size;
        if (usb_state.resp_off == usb_state.resp_len) {
            usb_state.resp_len = 0;
            usb_state.resp_off = 0;
        }
    }

    if (usb_state.resp_off == usb_state.resp_len) {
        usb_state.p_setup = 0;
    }
}

static inline void IRAM_ATTR usb_process_packet(uint8_t* data, uint32_t len) {
    // esp_rom_printf("%X\n", data[0] & 0xF);

    switch (data[0]) {
        case 0b00101101: usb_process_setup(data + 1, len - 1); break;
        case 0b11000011: usb_process_data(0, data + 1, len - 1); break;
        case 0b01001011: usb_process_data(1, data + 1, len - 1); break;
        case 0b01101001: usb_process_in(data + 1, len - 1); break;
        case 0b11010010: usb_process_ack(); break;

        default: 
            // esp_rom_printf("[usb/rx] unknown packet 0x%X\n", data[0]); 
            break;
    }
}

void IRAM_ATTR usb_main(void*) {
    // portDISABLE_INTERRUPTS();

    usb_init_isr();

    uint32_t ridx = 0;

    while (1) {
        // if (ridx != recv_idx) {
        //     printf("%X\n", recv_buf[ridx]);
        //     ridx++;
        //     ridx &= 0x1FF;
        // }

        if (ridx == pckt_idx) {
            continue;
        }

        usb_pckt_desc_t desc = pckt_buf[ridx];
        usb_process_packet(recv_buf + desc.offset + 1, desc.length - 1);

        ridx++;
        ridx &= 0xF;

        if (ridx == pckt_idx) {
            recv_idx = 0;
        }
    }
}

void app_main() {
    xTaskCreatePinnedToCore(
        usb_main,
        "usbdrv",
        8192,
        NULL,
        configMAX_PRIORITIES - 1,
        NULL,
        1
    );

    while (1);
}