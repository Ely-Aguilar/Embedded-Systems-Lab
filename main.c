
#include <stdint.h>

/* =========================================================
   HOLTER - nRF52840
   Sensor TMP103 por I2C (TWI0)
   Memoria MX25R por SPI1 clasico, sin EasyDMA
   ========================================================= */

#define REG(base, offset) \
    (*(volatile uint32_t *)((base) + (offset)))

#define TWI0_BASE  0x40003000UL
#define SPI1_BASE  0x40004000UL

#define I2C_TIMEOUT 1000000UL
#define SPI_TIMEOUT 1000000UL

/* ---------------- TWI0: I2C ---------------- */

#define TWI_TASKS_STARTRX   0x000
#define TWI_TASKS_STARTTX   0x008
#define TWI_TASKS_STOP      0x014

#define TWI_EVENTS_STOPPED  0x104
#define TWI_EVENTS_RXDREADY 0x108
#define TWI_EVENTS_TXDSENT  0x11C
#define TWI_EVENTS_ERROR    0x124

#define TWI_ENABLE          0x500
#define TWI_PSEL_SCL        0x508
#define TWI_PSEL_SDA        0x50C
#define TWI_RXD             0x518
#define TWI_TXD             0x51C
#define TWI_FREQUENCY       0x524
#define TWI_ADDRESS         0x588
#define TWI_ERRORSRC        0x4C4

/* ---------------- SPI1: SPI clasico ---------------- */

#define SPI_EVENTS_READY    0x108
#define SPI_ENABLE          0x500
#define SPI_PSEL_SCK        0x508
#define SPI_PSEL_MOSI       0x50C
#define SPI_PSEL_MISO       0x510
#define SPI_RXD             0x518
#define SPI_TXD             0x51C
#define SPI_FREQUENCY       0x524
#define SPI_CONFIG          0x554

/* ---------------- Variables globales ---------------- */

volatile uint8_t temperatura = 0;
volatile uint8_t identificacion[3] = {0, 0, 0};

volatile int estado_i2c = 0;
volatile int estado_spi = 0;

volatile uint32_t lecturas_i2c = 0;
volatile uint32_t lecturas_spi = 0;

/* =========================================================
   Espera de eventos
   ========================================================= */

static int esperar_evento(
    uint32_t base,
    uint32_t offset,
    uint32_t limite
)
{
    while (limite > 0) {
        if (REG(base, offset) != 0) {
            REG(base, offset) = 0;
            return 1;
        }
        limite--;
    }

    return 0;
}

/* =========================================================
   Inicializacion I2C - TWI0
   ========================================================= */

static void i2c_init(void)
{
    REG(TWI0_BASE, TWI_ENABLE) = 0;

    REG(TWI0_BASE, TWI_PSEL_SCL) = 26;
    REG(TWI0_BASE, TWI_PSEL_SDA) = 27;

    /* 400 kHz */
    REG(TWI0_BASE, TWI_FREQUENCY) = 0x06680000;

    /* Direccion TMP103 */
    REG(TWI0_BASE, TWI_ADDRESS) = 0x48;

    REG(TWI0_BASE, TWI_EVENTS_STOPPED) = 0;
    REG(TWI0_BASE, TWI_EVENTS_RXDREADY) = 0;
    REG(TWI0_BASE, TWI_EVENTS_TXDSENT) = 0;
    REG(TWI0_BASE, TWI_EVENTS_ERROR) = 0;

    REG(TWI0_BASE, TWI_ENABLE) = 5;
}

/* =========================================================
   Lectura de temperatura TMP103
   ========================================================= */

static int leer_temperatura(void)
{
    REG(TWI0_BASE, TWI_EVENTS_STOPPED) = 0;
    REG(TWI0_BASE, TWI_EVENTS_RXDREADY) = 0;
    REG(TWI0_BASE, TWI_EVENTS_TXDSENT) = 0;
    REG(TWI0_BASE, TWI_EVENTS_ERROR) = 0;


    /* Seleccionar registro 0x00 */
    REG(TWI0_BASE, TWI_TXD) = 0x00;
    REG(TWI0_BASE, TWI_TASKS_STARTTX) = 1;

    if (!esperar_evento(
            TWI0_BASE,
            TWI_EVENTS_TXDSENT,
            I2C_TIMEOUT)) {

        estado_i2c = -1;
        REG(TWI0_BASE, TWI_TASKS_STOP) = 1;
        return 0;
    }

    if (REG(TWI0_BASE, TWI_EVENTS_ERROR) != 0) {
        estado_i2c = (int)REG(TWI0_BASE, TWI_ERRORSRC);
        REG(TWI0_BASE, TWI_EVENTS_ERROR) = 0;

        REG(TWI0_BASE, TWI_TASKS_STOP) = 1;
        return 0;
    }

    /* Solicitar recepcion */
    REG(TWI0_BASE, TWI_EVENTS_RXDREADY) = 0;
    REG(TWI0_BASE, TWI_TASKS_STARTRX) = 1;

    if (!esperar_evento(
            TWI0_BASE,
            TWI_EVENTS_RXDREADY,
            I2C_TIMEOUT)) {

        estado_i2c = -2;
        REG(TWI0_BASE, TWI_TASKS_STOP) = 1;
        return 0;
    }

    /* Guardar dato */
    temperatura = (uint8_t)REG(TWI0_BASE, TWI_RXD);

    /* Finalizar comunicacion */
    REG(TWI0_BASE, TWI_EVENTS_STOPPED) = 0;
    REG(TWI0_BASE, TWI_TASKS_STOP) = 1;

    if (!esperar_evento(
            TWI0_BASE,
            TWI_EVENTS_STOPPED,
            I2C_TIMEOUT)) {

        estado_i2c = -3;
        return 0;
    }

    estado_i2c = 1;
    lecturas_i2c++;

    return 1;
}

/* =========================================================
   Inicializacion SPI1 clasico
   ========================================================= */

static void spi_init(void)
{
    REG(SPI1_BASE, SPI_ENABLE) = 0;

    REG(SPI1_BASE, SPI_PSEL_SCK) = 13;
    REG(SPI1_BASE, SPI_PSEL_MOSI) = 15;
    REG(SPI1_BASE, SPI_PSEL_MISO) = 14;

    /* 8 MHz */
    REG(SPI1_BASE, SPI_FREQUENCY) = 0x80000000;

    /* Modo SPI 0 */
    REG(SPI1_BASE, SPI_CONFIG) = 0;

    REG(SPI1_BASE, SPI_EVENTS_READY) = 0;

    REG(SPI1_BASE, SPI_ENABLE) = 1;
}

/* =========================================================
   Transferencia de un byte SPI
   ========================================================= */
static int spi_transfer(uint8_t dato, volatile uint8_t *recibido)
{
    REG(SPI1_BASE, SPI_EVENTS_READY) = 0;

    REG(SPI1_BASE, SPI_TXD) = dato;

    if (!esperar_evento(
            SPI1_BASE,
            SPI_EVENTS_READY,
            SPI_TIMEOUT)) {

        estado_spi = -1;
        return 0;
    }

    *recibido = (uint8_t)REG(SPI1_BASE, SPI_RXD);

    return 1;
}

/* =========================================================
   Identificacion JEDEC de la flash MX25R
   Se ejecuta una sola vez
   ========================================================= */

static int leer_identificacion_flash(void)
{
    uint8_t recibido;

    /* Enviar comando JEDEC ID */
    if (!spi_transfer(0x9F, &recibido)) {
        estado_spi = -1;
        return 0;
    }

    /* Leer los tres bytes de identificacion */
    for (int i = 0; i < 3; i++) {
        if (!spi_transfer(0xFF, &identificacion[i])) {
            estado_spi = -2;
            return 0;
        }
    }

    estado_spi = 1;
    lecturas_spi++;

    return 1;
}

/* =========================================================
   Programa principal
   ========================================================= */

int main(void)
{
    i2c_init();
    spi_init();

    estado_i2c = 0;
    estado_spi = 0;

    /* Leer identificacion flash una sola vez */
    leer_identificacion_flash();

    /* Continuar con el sensor I2C */
    while (1) {

        leer_temperatura();

        /* Pausa entre lecturas */
        for (volatile uint32_t i = 0; i < 100000; i++) {
            __asm volatile ("nop");
        }
    }

    return 0;
}

/* =========================================================
   Vector de interrupciones y arranque
   ========================================================= */

void Reset_Handler(void);

static void Default_Handler(void)
{
    while (1) {
    }
}

__attribute__((section(".isr_vector"), used))
const uintptr_t vector_table[64] = {
    [0] = 0x20040000UL,
    [1] = (uintptr_t)Reset_Handler,
    [2 ... 63] = (uintptr_t)Default_Handler
};

void Reset_Handler(void)
{
    main();

    while (1) {
    }
}
