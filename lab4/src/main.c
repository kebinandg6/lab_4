#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "esp_log.h"
#include "driver/spi_master.h"
#include "esp_timer.h"

#include "esp_bt.h"
#include "nvs_flash.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_gap.h"
#include "host/ble_gatt.h"
#include "host/ble_uuid.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "esp_rom_sys.h"

static const char *ETIQUETA = "SISTEMA_ACCESO";

#define LINEA_SCL 22
#define LINEA_SDA 21
#define VELOCIDAD_I2C 100000
#define PUERTO_I2C  I2C_NUM_0

#define SPI_MISO 19
#define SPI_MOSI 23
#define SPI_SCK  18
#define SPI_SDA  5 
#define RFID_RST 4

#define LED_AZUL 27
#define PIN_ALARMA 12
#define LED_VERDE 26
#define LED_ROJO 25


#define DIR_RTC 0x68
#define REG_RTC_SEG  0x00
#define DIR_PANTALLA 0x27
#define PANTALLA_LUZ 0x08
#define PANTALLA_EN 0x04
#define PANTALLA_MODO_CMD 0x00
#define PANTALLA_MODO_DATO 0x01

#define RFID_REG_CMD         0x01
#define RFID_REG_IRQ         0x04
#define RFID_REG_ERROR       0x06
#define RFID_REG_FIFO_DATO   0x09
#define RFID_REG_FIFO_NIVEL  0x0A
#define RFID_REG_CONTROL     0x0C
#define RFID_REG_BIT_TRAMA   0x0D
#define RFID_REG_MODO        0x11
#define RFID_REG_TX_CTRL     0x14
#define RFID_REG_TX_ASK      0x15
#define RFID_REG_T_MODO      0x2A
#define RFID_REG_T_PREESC    0x2B
#define RFID_REG_T_RECARGA_H 0x2C
#define RFID_REG_T_RECARGA_L 0x2D
#define RFID_REG_VERSION     0x37

#define PICC_SOLICITUD       0x26
#define PICC_ANTICOLISION    0x93

#define RFID_CMD_REPOSO      0x00
#define RFID_CMD_TRANSCEPTOR 0x0C
#define RFID_CMD_REINICIO    0x0F

#define NOMBRE_DISPOSITIVO "PanelHMI"

static esp_timer_handle_t temporizador_parpadeo_rojo = NULL;  
static esp_timer_handle_t temporizador_apagar_verde  = NULL;  
static esp_timer_handle_t temporizador_apagar_alarma = NULL;  
static esp_timer_handle_t temporizador_restaurar_lcd = NULL;  
static bool parpadeo_en_curso = false;  
static int contador_parpadeo = 0;

typedef enum {
    MODO_CERRADO,
    MODO_ABIERTO
} modo_sistema_t;
modo_sistema_t modoActual = MODO_CERRADO;

static spi_device_handle_t dispositivo_rfid = NULL;

uint8_t tarjeta_valida[4] = {0x0A, 0xB7, 0x2B, 0x07};

static uint8_t tipo_direccion_local; 
static uint16_t id_conexion = BLE_HS_CONN_HANDLE_NONE; 
static uint16_t handle_caracteristica_tx;  
static bool notificacion_activa = false; 

static char texto_recibido[17] = "Sin mensajes";
static bool hay_texto_nuevo = false;

static const ble_uuid128_t uuid_servicio_uart =
    BLE_UUID128_INIT(0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x01,0x00,0x40,0x6e);

static const ble_uuid128_t uuid_recepcion =
    BLE_UUID128_INIT(0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x02,0x00,0x40,0x6e);

static const ble_uuid128_t uuid_transmision =
    BLE_UUID128_INIT(0x9e,0xca,0xdc,0x24,0x0e,0xe5,0xa9,0xe0,0x93,0xf3,0xa3,0xb5,0x03,0x00,0x40,0x6e);

static int callback_recepcion(uint16_t ch, uint16_t ah,
                       struct ble_gatt_access_ctxt *ctxt, void *arg){
            uint8_t datos[64];
            uint16_t longitud = 0;
            int rc = ble_hs_mbuf_to_flat(ctxt->om, datos, sizeof(datos)-1, &longitud);
            if (rc != 0) return BLE_ATT_ERR_UNLIKELY;
            
            datos[longitud] = '\0';
    
    if (modoActual == MODO_ABIERTO) {
        strncpy(texto_recibido, (char*)datos, 16);
        texto_recibido[16] = '\0';
        hay_texto_nuevo = true;
        ESP_LOGI(ETIQUETA, "Texto recibido: %s", texto_recibido);
    }
    return 0;
    }

static int callback_transmision(uint16_t ch, uint16_t ah,
                      struct ble_gatt_access_ctxt *ctxt, void *arg){
                        return 0;
                    }

static const struct ble_gatt_svc_def tabla_servicios_gatt[] = {
    {
        
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &uuid_servicio_uart.u,

        .characteristics = (struct ble_gatt_chr_def[]) {

            
            {
                .uuid = &uuid_recepcion.u,
                .access_cb = callback_recepcion,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },

            {
                .uuid = &uuid_transmision.u,
                .access_cb = callback_transmision,
                .val_handle = &handle_caracteristica_tx,
                .flags = BLE_GATT_CHR_F_NOTIFY,
            },
            { 0 } 
        },
    },
    { 0 } 
};

static void iniciar_anuncio_ble(void);

static int callback_eventos_gap(struct ble_gap_event *evento, void *arg) {
    switch (evento->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (evento->connect.status == 0) {
            id_conexion = evento->connect.conn_handle;
            ESP_LOGI(ETIQUETA, "Dispositivo movil conectado");
        } else {
            iniciar_anuncio_ble();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(ETIQUETA, "Dispositivo movil desconectado");
        id_conexion = BLE_HS_CONN_HANDLE_NONE;
        notificacion_activa = false;
        iniciar_anuncio_ble(); 
        return 0;

    case BLE_GAP_EVENT_SUBSCRIBE:
        if (evento->subscribe.attr_handle == handle_caracteristica_tx) {
            notificacion_activa = evento->subscribe.cur_notify;
            ESP_LOGI(ETIQUETA, "Suscripcion TX: %s",
                    notificacion_activa ? "ON" : "OFF");
        }
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        iniciar_anuncio_ble();
        return 0;

    default:
        return 0;
    }
}

static void iniciar_anuncio_ble(void) {
    struct ble_hs_adv_fields campos;
    struct ble_hs_adv_fields respuesta;
    struct ble_gap_adv_params parametros;
    
    memset(&campos, 0, sizeof(campos));
    campos.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    campos.uuids128 = (ble_uuid128_t *)&uuid_servicio_uart;
    campos.num_uuids128 = 1;
    campos.uuids128_is_complete = 1;
    ble_gap_adv_set_fields(&campos);
    
    memset(&respuesta, 0, sizeof(respuesta));
    const char *nombre = ble_svc_gap_device_name();
    respuesta.name = (uint8_t *)nombre;
    respuesta.name_len = strlen(nombre);
    respuesta.name_is_complete = 1;
    ble_gap_adv_rsp_set_fields(&respuesta);
    
    memset(&parametros, 0, sizeof(parametros));
    parametros.conn_mode = BLE_GAP_CONN_MODE_UND;
    parametros.disc_mode = BLE_GAP_DISC_MODE_GEN;
    ble_gap_adv_start(tipo_direccion_local, NULL, BLE_HS_FOREVER,
                    &parametros, callback_eventos_gap, NULL);
    ESP_LOGI(ETIQUETA, "Anunciando como: %s", NOMBRE_DISPOSITIVO);
}

static void al_sincronizar_ble(void){
    ble_hs_id_infer_auto(0, &tipo_direccion_local);
    iniciar_anuncio_ble();
}
static void al_reiniciar_ble(int motivo){
    ESP_LOGE(ETIQUETA, "Reinicio del stack BLE, motivo: %d", motivo);
}

static void tarea_ble(void *p){
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void configurar_bluetooth(void) {
    esp_err_t resultado = nvs_flash_init();
    if (resultado == ESP_ERR_NVS_NO_FREE_PAGES ||
        resultado == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);
    
    nimble_port_init();
    
    ble_svc_gap_init();
    ble_svc_gatt_init();
    
    ble_svc_gap_device_name_set(NOMBRE_DISPOSITIVO);
    
    ble_hs_cfg.sync_cb  = al_sincronizar_ble;
    ble_hs_cfg.reset_cb = al_reiniciar_ble;
    
    ble_gatts_count_cfg(tabla_servicios_gatt);
    ble_gatts_add_svcs(tabla_servicios_gatt);
    
    nimble_port_freertos_init(tarea_ble);
    ESP_LOGI(ETIQUETA, "Bluetooth inicializado como %s", NOMBRE_DISPOSITIVO);
}

static void rfid_escribir_registro(uint8_t reg, uint8_t valor){
    uint8_t trama[2] = {(reg << 1) & 0x7E, valor};
    spi_transaction_t transaccion = {
        .length = 16,
        .tx_buffer = trama
    };
    spi_device_transmit(dispositivo_rfid, &transaccion);
}

static uint8_t rfid_leer_registro(uint8_t reg){
    uint8_t trama_tx[2] = { ((reg << 1) & 0x7E) | 0x80, 0x00 };
    uint8_t trama_rx[2] = {0};
    spi_transaction_t transaccion = {
        .length = 16,
        .tx_buffer = trama_tx,
        .rx_buffer = trama_rx
    };
    spi_device_transmit(dispositivo_rfid, &transaccion);
    return trama_rx[1];
}

static void rfid_activar_bits(uint8_t reg, uint8_t mascara){
    rfid_escribir_registro(reg, rfid_leer_registro(reg) | mascara);
}

static void rfid_configurar(void){
    spi_bus_config_t config_bus = {
        .miso_io_num = SPI_MISO,
        .mosi_io_num = SPI_MOSI,
        .sclk_io_num = SPI_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1
    };
    spi_bus_initialize(SPI2_HOST, &config_bus, SPI_DMA_CH_AUTO);
    spi_device_interface_config_t config_dispositivo = {
        .clock_speed_hz = 1000000,
        .mode = 0,
        .spics_io_num = SPI_SDA,
        .queue_size = 5
    };

    spi_bus_add_device(SPI2_HOST, &config_dispositivo, &dispositivo_rfid);
    gpio_set_direction(RFID_RST, GPIO_MODE_OUTPUT);
    gpio_set_level(RFID_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(RFID_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(50));
    rfid_escribir_registro(RFID_REG_CMD, RFID_CMD_REINICIO);
    vTaskDelay(pdMS_TO_TICKS(50));
    rfid_escribir_registro(RFID_REG_T_MODO, 0x80);
    rfid_escribir_registro(RFID_REG_T_PREESC, 0xA9);
    rfid_escribir_registro(RFID_REG_T_RECARGA_H, 0x03);
    rfid_escribir_registro(RFID_REG_T_RECARGA_L, 0xE8);
    rfid_escribir_registro(RFID_REG_TX_ASK, 0x40);
    rfid_escribir_registro(RFID_REG_MODO, 0x3D);
    rfid_activar_bits(RFID_REG_TX_CTRL, 0x03);
    ESP_LOGI(ETIQUETA, "Lector RFID RC522 configurado correctamente");
}

static bool rfid_detectar_tarjeta(void){
    rfid_escribir_registro(RFID_REG_BIT_TRAMA, 0x07);
    rfid_escribir_registro(RFID_REG_IRQ, 0x7F);
    rfid_escribir_registro(RFID_REG_FIFO_NIVEL, 0x80);
    rfid_escribir_registro(RFID_REG_FIFO_DATO, PICC_SOLICITUD);
    rfid_escribir_registro(RFID_REG_CMD, RFID_CMD_TRANSCEPTOR);
    rfid_escribir_registro(RFID_REG_BIT_TRAMA, 0x87);
    vTaskDelay(pdMS_TO_TICKS(50));
    uint8_t irq = rfid_leer_registro(RFID_REG_IRQ);
    return (irq & 0x20) ? true : false;
}

static bool rfid_obtener_uid(uint8_t *identificador){
    uint8_t comando[2] = {PICC_ANTICOLISION, 0x20};
    rfid_escribir_registro(RFID_REG_BIT_TRAMA, 0x00);  
    rfid_escribir_registro(RFID_REG_IRQ, 0x7F);
    rfid_escribir_registro(RFID_REG_FIFO_NIVEL, 0x80);
    rfid_escribir_registro(RFID_REG_FIFO_DATO, comando[0]);
    rfid_escribir_registro(RFID_REG_FIFO_DATO, comando[1]);
    rfid_escribir_registro(RFID_REG_CMD, RFID_CMD_TRANSCEPTOR);
    rfid_activar_bits(RFID_REG_BIT_TRAMA, 0x80);  
    vTaskDelay(pdMS_TO_TICKS(50));
    uint8_t cantidad = rfid_leer_registro(RFID_REG_FIFO_NIVEL);
    if(cantidad < 4) return false;
    for(int i=0; i<4; i++){
        identificador[i] = rfid_leer_registro(RFID_REG_FIFO_DATO);
    }
    return true;
}

#define PANTALLA_RS        0x01
#define PANTALLA_HABILITACION    0x04
#define PANTALLA_RETROILUM 0x08
static void pantalla_enviar_byte(uint8_t dato){
    i2c_master_write_to_device(PUERTO_I2C, DIR_PANTALLA, &dato, 1, pdMS_TO_TICKS(100));
}
static void pantalla_pulso_habilitacion(uint8_t dato){
    pantalla_enviar_byte(dato | PANTALLA_HABILITACION | PANTALLA_RETROILUM);
    esp_rom_delay_us(1000);
    pantalla_enviar_byte((dato & ~PANTALLA_HABILITACION) | PANTALLA_RETROILUM);
    esp_rom_delay_us(1000);
}

static void pantalla_enviar_nibble(uint8_t nibble, uint8_t modo){
    uint8_t dato = (nibble & 0xF0) | modo | PANTALLA_RETROILUM;
    pantalla_pulso_habilitacion(dato);
}

static void pantalla_enviar_dato(uint8_t valor, uint8_t modo){
    pantalla_enviar_nibble(valor & 0xF0, modo);
    pantalla_enviar_nibble((valor << 4) & 0xF0, modo);
}

static void pantalla_comando(uint8_t instruccion){
    pantalla_enviar_dato(instruccion, 0);
}

static void pantalla_caracter(uint8_t simbolo){
    pantalla_enviar_dato(simbolo, PANTALLA_RS);
}

static void pantalla_limpiar(void){
    pantalla_comando(0x01);
    vTaskDelay(pdMS_TO_TICKS(5));
}

static void pantalla_configurar(void){
    vTaskDelay(pdMS_TO_TICKS(100));
    pantalla_enviar_nibble(0x30, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    pantalla_enviar_nibble(0x30, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    pantalla_enviar_nibble(0x30, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    pantalla_enviar_nibble(0x20, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    pantalla_comando(0x28); 
    vTaskDelay(pdMS_TO_TICKS(5));
    pantalla_comando(0x08); 
    vTaskDelay(pdMS_TO_TICKS(5));
    pantalla_limpiar();
    pantalla_comando(0x06); 
    vTaskDelay(pdMS_TO_TICKS(5));
    pantalla_comando(0x0C); 
    vTaskDelay(pdMS_TO_TICKS(5));
}

static void pantalla_posicionar(uint8_t columna, uint8_t fila){
    pantalla_comando((fila == 0 ? 0x80 : 0xC0) + columna);
}

static void pantalla_escribir(const char *cadena){
    while (*cadena) {
        pantalla_caracter((uint8_t)*cadena++);
    }
}

static void pantalla_escribir_16(const char *cadena){
    char bufer[17];
    memset(bufer, ' ', 16);

    for (int i = 0; i < 16 && cadena[i] != '\0'; i++) {
        bufer[i] = cadena[i];
    }
    bufer[16] = '\0';
    pantalla_escribir(bufer);
}
uint8_t convertir_dec_bcd(uint8_t decimal){
    return ((decimal / 10) << 4) | (decimal % 10);
}
uint8_t convertir_bcd_dec(uint8_t bcd) {
    return ((bcd >> 4)*10) + (bcd & 0x0F);
}
void configurar_bus_i2c(void){
    i2c_config_t ajustes = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = LINEA_SDA,
        .scl_io_num = LINEA_SCL,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = VELOCIDAD_I2C,
    };
    i2c_param_config(PUERTO_I2C, &ajustes);
    i2c_driver_install(PUERTO_I2C, ajustes.mode, 0,0,0);
    ESP_LOGI(ETIQUETA, "Bus I2C configurado");
}

static int bcd_hacia_decimal(uint8_t val) {
    return ((val >> 4) * 10) + (val & 0x0F);
}

static uint8_t decimal_hacia_bcd(int val) {
    return ((val / 10) << 4) | (val % 10);
}

static void reloj_establecer_hora(int hora, int minuto, int segundo) {
    uint8_t datos[4];
    datos[0] = 0x00;                                
    datos[1] = decimal_hacia_bcd(segundo) & 0x7F;   
    datos[2] = decimal_hacia_bcd(minuto);
    datos[3] = decimal_hacia_bcd(hora);
    i2c_master_write_to_device(PUERTO_I2C, DIR_RTC, datos, 4, pdMS_TO_TICKS(200));
}

static void reloj_obtener_hora(uint8_t *hora, uint8_t *minuto, uint8_t *segundo) {
    uint8_t reg = 0x00;
    uint8_t datos[3] = {0};

    esp_err_t resultado = i2c_master_write_read_device(
        PUERTO_I2C,
        DIR_RTC,
        &reg,
        1,
        datos,
        3,
        pdMS_TO_TICKS(200)
    );

    if (resultado != ESP_OK) {
        *hora = 0; *minuto = 0; *segundo = 0;
        return;
    }

    int seg = bcd_hacia_decimal(datos[0] & 0x7F);   
    int min = bcd_hacia_decimal(datos[1]);
    int hrs = bcd_hacia_decimal(datos[2] & 0x3F);
    
    if (hrs > 23 || min > 59 || seg > 59) {
        *hora = 0; *minuto = 0; *segundo = 0;
        return;
    }

    *hora    = (uint8_t)hrs;
    *minuto  = (uint8_t)min;
    *segundo = (uint8_t)seg;
}

static void al_parpadear_led_rojo(void *arg){
    if (contador_parpadeo < 6) {
        gpio_set_level (LED_ROJO, (contador_parpadeo % 2 == 0) ? 1 : 0);
        contador_parpadeo++;
    } else {
        gpio_set_level (LED_ROJO, 1);   
        esp_timer_stop(temporizador_parpadeo_rojo);
        parpadeo_en_curso = false;       
    }
}

static void al_apagar_led_verde(void *arg){
    gpio_set_level(LED_VERDE, 0);
}

static void al_apagar_alarma(void *arg){
    gpio_set_level(PIN_ALARMA, 0);
}

static void al_restaurar_pantalla(void *arg){
    pantalla_limpiar();
    pantalla_posicionar(0, 0);
    pantalla_escribir_16("Panel bloqueado");
    pantalla_posicionar(0, 1);
    pantalla_escribir_16("Acerque cred.");
}

void app_main(){
    gpio_set_direction (LED_ROJO, GPIO_MODE_OUTPUT);
    gpio_set_direction(LED_VERDE, GPIO_MODE_OUTPUT);
    gpio_set_direction(LED_AZUL, GPIO_MODE_OUTPUT);
    gpio_set_direction(PIN_ALARMA, GPIO_MODE_OUTPUT);
    gpio_set_level (LED_ROJO, 1);
    gpio_set_level(LED_VERDE, 0);
    gpio_set_level(LED_AZUL, 0);
    gpio_set_level(PIN_ALARMA, 0);
    configurar_bus_i2c();
    pantalla_configurar();
    reloj_establecer_hora(15,36 , 0);
    vTaskDelay(pdMS_TO_TICKS(300));
    rfid_configurar();
    ESP_LOGI(ETIQUETA, "Arrancando sistema...");
    configurar_bluetooth();
    ESP_LOGI(ETIQUETA, "Bluetooth activo");
    pantalla_posicionar(0, 0);
    pantalla_escribir_16("Panel bloqueado");
    pantalla_posicionar(0, 1);
    pantalla_escribir_16("Acerque cred.");
    
    esp_timer_create_args_t args_parpadeo = {
        .callback = al_parpadear_led_rojo,
        .name = "parpadeo_rojo"
    };
    esp_timer_create(&args_parpadeo, &temporizador_parpadeo_rojo);
    esp_timer_create_args_t args_verde = {
        .callback = al_apagar_led_verde,
        .name = "apagar_verde"
    };
    esp_timer_create(&args_verde, &temporizador_apagar_verde);

    esp_timer_create_args_t args_alarma = {
        .callback = al_apagar_alarma,
        .name = "apagar_alarma"
    };
    esp_timer_create(&args_alarma, &temporizador_apagar_alarma);

    esp_timer_create_args_t args_pantalla = {
        .callback = al_restaurar_pantalla,
        .name = "restaurar_lcd"
    };
    esp_timer_create(&args_pantalla, &temporizador_restaurar_lcd);
    
    uint8_t hrs = 0, min = 0, seg = 0;
    uint8_t identificador[4];
    while (1) {
        
        gpio_set_level(LED_AZUL,
            (modoActual == MODO_ABIERTO) ? 1 : 0);
        
        if (!parpadeo_en_curso) {
            gpio_set_level (LED_ROJO,
                (modoActual == MODO_CERRADO) ? 1 : 0);
        }
        
        if (modoActual == MODO_ABIERTO) {
            reloj_obtener_hora(&hrs, &min, &seg);
            pantalla_posicionar(0, 0);
            pantalla_escribir_16(texto_recibido);
            char cadena_hora[17];
            snprintf(cadena_hora, sizeof(cadena_hora),
                    "%02d:%02d:%02d", hrs, min, seg);
            pantalla_posicionar(0, 1);
            pantalla_escribir_16(cadena_hora);
        }
        ESP_LOGI(ETIQUETA, "Esperando tarjeta...");
        if (rfid_detectar_tarjeta()) {
            if (rfid_obtener_uid(identificador)) {
                ESP_LOGI(ETIQUETA, "UID leido: %02X:%02X:%02X:%02X",
                        identificador[0], identificador[1], identificador[2], identificador[3]);
                bool es_valida = true;
                for (int i = 0; i < 4; i++) {
                    if (identificador[i] != tarjeta_valida[i]) {
                        es_valida = false;
                    }
                }
                pantalla_limpiar();
                if (es_valida) {
                    if (modoActual == MODO_CERRADO) {
                        modoActual = MODO_ABIERTO;
                        gpio_set_level (LED_ROJO, 0);
                        gpio_set_level(LED_VERDE, 1);
                        esp_timer_start_once(temporizador_apagar_verde,
                                            1000000);
                        gpio_set_level(PIN_ALARMA, 1);
                        esp_timer_start_once(temporizador_apagar_alarma,
                                            150000);
                        reloj_obtener_hora(&hrs, &min, &seg);
                        pantalla_posicionar(0, 0);
                        pantalla_escribir_16("Acceso concedido");
                        char cadena_hora[17];
                        snprintf(cadena_hora, sizeof(cadena_hora),
                                "%02d:%02d:%02d", hrs, min, seg);
                        pantalla_posicionar(0, 1);
                        pantalla_escribir_16(cadena_hora);
                    } else {
                        modoActual = MODO_CERRADO;
                        gpio_set_level (LED_ROJO, 1);
                        gpio_set_level(PIN_ALARMA, 1);
                        esp_timer_start_once(temporizador_apagar_alarma,
                                            200000);
                        pantalla_posicionar(0, 0);
                        pantalla_escribir_16("Sesion cerrada");
                        esp_timer_start_once(temporizador_restaurar_lcd,
                                            1500000);
                    }
                } else {
                    modoActual = MODO_CERRADO;
                    gpio_set_level (LED_ROJO, 0);
                    parpadeo_en_curso = true;
                    contador_parpadeo = 0;
                    esp_timer_start_periodic(temporizador_parpadeo_rojo,
                                            300000);
                    gpio_set_level(PIN_ALARMA, 1);
                    esp_timer_start_once(temporizador_apagar_alarma,
                                        2000000);
                    pantalla_posicionar(0, 0);
                    pantalla_escribir_16("Acceso denegado");
                    pantalla_posicionar(0, 1);
                    pantalla_escribir_16("UID no registrado");
                    esp_timer_start_once(temporizador_restaurar_lcd,
                                        3500000);
                }
                vTaskDelay(pdMS_TO_TICKS(2000));
            }
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}