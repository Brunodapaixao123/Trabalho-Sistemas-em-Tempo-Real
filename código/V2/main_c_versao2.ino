#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include "GPIO_I2C.h"
#include "galileo_support.h"

// Declaracoes explicitas para uso em C (no GPIO_I2C.h estao dentro de #ifdef __cplusplus)
extern void vGalileoSetExpanderBitDirection(uint32_t ExpanderAddr, uint32_t GpioNum, uint8_t CfgAsInput);
extern void vGalileoSetExpanderBitLevel(uint32_t ExpanderAddr, uint32_t GpioNum, uint8_t HighLevel);

// Mapeamento logico (0..47) e pinos fisicos de referencia na placa
// Verde: pino 7 / bit 22 -> IOEXP1 (0x26), pino local 6 (22 - 16)
// Amarelo: pino 10 / bit 11 -> IOEXP0 (0x25), pino local 11
// Vermelho: pino 12 / bit 27 -> IOEXP1 (0x26), pino local 11 (27 - 16)
// Buzzer: pino 3 / bit 46 -> IOEXP2 (0x27), pino local 14 (46 - 32)
#define BIT_LED_VERDE     22u
#define BIT_LED_AMARELO   11u
#define BIT_LED_VERMELHO  27u
#define BIT_BUZZER        46u

#define GALILEO_ESP_UART_PORT  CLIENT_SERIAL_PORT

#define PERIODO_UART_MS        20u
#define PERIODO_ATUACAO_MS     100u
#define PERIODO_PISCA_MS       250u
#define TIMEOUT_COM_MS         2500u

#define LIMITE_BPM_AMARELO     100
#define LIMITE_BPM_VERMELHO    120

typedef enum {
    ESTADO_VERDE = 0,
    ESTADO_AMARELO,
    ESTADO_VERMELHO,
    ESTADO_INVALIDO
} EstadoSistema_t;

typedef struct {
    EstadoSistema_t estado;
    int bpm;
    TickType_t tickRecebimento;
} MensagemEstado_t;

static QueueHandle_t xFilaEstados = NULL;
static SemaphoreHandle_t xMutexBus = NULL;
static volatile uint32_t gBytesBrutosUart = 0u;

static void decodificarBitExpansor(uint32_t bitLogico, uint32_t *expAddr, uint8_t *pinoLocal) {
    if (bitLogico < 16u) {
        *expAddr = GALILEO_GEN2_IOEXP0_7BIT_SLAVE_ADDR;
        *pinoLocal = (uint8_t)bitLogico;
    } else if (bitLogico < 32u) {
        *expAddr = GALILEO_GEN2_IOEXP1_7BIT_SLAVE_ADDR;
        *pinoLocal = (uint8_t)(bitLogico - 16u);
    } else {
        *expAddr = GALILEO_GEN2_IOEXP2_7BIT_SLAVE_ADDR;
        *pinoLocal = (uint8_t)(bitLogico - 32u);
    }
}

static void configurarBitSaida(uint32_t bitLogico) {
    uint32_t expAddr = 0;
    uint8_t pinoLocal = 0;
    decodificarBitExpansor(bitLogico, &expAddr, &pinoLocal);

    // No PCAL9555A: CfgAsInput = 0 (FALSE) configura como saida
    vGalileoSetExpanderBitDirection(expAddr, pinoLocal, 0u);
}

static void escreverBitLogicoSemMutex(uint32_t bitLogico, bool ligado) {
    uint32_t expAddr = 0;
    uint8_t pinoLocal = 0;
    decodificarBitExpansor(bitLogico, &expAddr, &pinoLocal);

    vGalileoSetExpanderBitLevel(expAddr, pinoLocal, ligado ? 1u : 0u);
}

static void escreverBitLogico(uint32_t bitLogico, bool ligado) {
    if (xMutexBus != NULL && xSemaphoreTake(xMutexBus, pdMS_TO_TICKS(50)) == pdTRUE) {
        escreverBitLogicoSemMutex(bitLogico, ligado);
        xSemaphoreGive(xMutexBus);
    } else {
        escreverBitLogicoSemMutex(bitLogico, ligado);
    }
}

static void inicializarAtuadores(void) {
    configurarBitSaida(BIT_LED_VERDE);
    configurarBitSaida(BIT_LED_AMARELO);
    configurarBitSaida(BIT_LED_VERMELHO);
    configurarBitSaida(BIT_BUZZER);

    escreverBitLogicoSemMutex(BIT_LED_VERDE, false);
    escreverBitLogicoSemMutex(BIT_LED_AMARELO, false);
    escreverBitLogicoSemMutex(BIT_LED_VERMELHO, false);
    escreverBitLogicoSemMutex(BIT_BUZZER, false);
}

static void aplicarEstadoAtuadores(EstadoSistema_t estado, bool ledInvalidoLigado) {
    escreverBitLogico(BIT_LED_VERDE, false);
    escreverBitLogico(BIT_LED_AMARELO, false);
    escreverBitLogico(BIT_LED_VERMELHO, false);
    escreverBitLogico(BIT_BUZZER, false);

    switch (estado) {
        case ESTADO_VERDE:
            escreverBitLogico(BIT_LED_VERDE, true);
            break;

        case ESTADO_AMARELO:
            escreverBitLogico(BIT_LED_AMARELO, true);
            break;

        case ESTADO_VERMELHO:
            escreverBitLogico(BIT_LED_VERMELHO, true);
            escreverBitLogico(BIT_BUZZER, true);
            break;

        case ESTADO_INVALIDO:
        default:
            escreverBitLogico(BIT_LED_AMARELO, ledInvalidoLigado);
            break;
    }
}

static EstadoSistema_t bpmParaEstado(int bpm) {
    if (bpm < LIMITE_BPM_AMARELO) {
        return ESTADO_VERDE;
    } else if (bpm < LIMITE_BPM_VERMELHO) {
        return ESTADO_AMARELO;
    } else {
        return ESTADO_VERMELHO;
    }
}

static bool lerBpmSerialUART(int *bpmOut) {
    static char linhaBuf[16];
    static size_t idx = 0;
    static bool temDigito = false;
    bool pacotePronto = false;

    for (;;) {
        uint8_t byteLido = ucGalileoGetchar();
        if (byteLido == 0) {
            break;
        }

        gBytesBrutosUart++;

        char c = (char)byteLido;
        if (c == '\r') {
            continue;
        }

        if (c == '\n') {
            linhaBuf[idx] = '\0';
            if (temDigito && idx > 0) {
                int bpm = 0;
                for (size_t i = 0; i < idx; i++) {
                    if (linhaBuf[i] >= '0' && linhaBuf[i] <= '9') {
                        bpm = (bpm * 10) + (linhaBuf[i] - '0');
                    }
                }
                *bpmOut = bpm;
                pacotePronto = true;
            }
            idx = 0;
            temDigito = false;
        } else if (c >= '0' && c <= '9') {
            if (idx < (sizeof(linhaBuf) - 1)) {
                linhaBuf[idx++] = c;
                temDigito = true;
            } else {
                idx = 0;
                temDigito = false;
            }
        }
    }

    return pacotePronto;
}

static void vTaskRecepcaoUART(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriodo = pdMS_TO_TICKS(PERIODO_UART_MS);

    MensagemEstado_t msg;
    int bpmLido = 0;

    for (;;) {
        if (lerBpmSerialUART(&bpmLido)) {
            msg.bpm = bpmLido;
            msg.estado = bpmParaEstado(bpmLido);
            msg.tickRecebimento = xTaskGetTickCount();

            xQueueOverwrite(xFilaEstados, &msg);
        }

        vTaskDelayUntil(&xLastWakeTime, xPeriodo);
    }
}

static void vTaskControleAtuadores(void *pvParameters) {
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriodo = pdMS_TO_TICKS(PERIODO_ATUACAO_MS);
    const TickType_t xTimeout = pdMS_TO_TICKS(TIMEOUT_COM_MS);
    const TickType_t xPeriodoPisca = pdMS_TO_TICKS(PERIODO_PISCA_MS);

    MensagemEstado_t msgRecebida;
    EstadoSistema_t estadoAtivo = ESTADO_INVALIDO;
    TickType_t ultimoTickValido = 0;
    bool recebeuAlgumaVez = false;
    bool ledInvalidoLigado = false;
    TickType_t ultimoTickPisca = xTaskGetTickCount();

    aplicarEstadoAtuadores(ESTADO_INVALIDO, false);

    for (;;) {
        if (xQueueReceive(xFilaEstados, &msgRecebida, 0) == pdPASS) {
            estadoAtivo = msgRecebida.estado;
            ultimoTickValido = msgRecebida.tickRecebimento;
            recebeuAlgumaVez = true;
        }

        TickType_t agora = xTaskGetTickCount();
        if (!recebeuAlgumaVez || ((agora - ultimoTickValido) > xTimeout)) {
            estadoAtivo = ESTADO_INVALIDO;
        }

        if (estadoAtivo == ESTADO_INVALIDO) {
            if ((agora - ultimoTickPisca) >= xPeriodoPisca) {
                ultimoTickPisca = agora;
                ledInvalidoLigado = !ledInvalidoLigado;
            }
        } else {
            ledInvalidoLigado = false;
            ultimoTickPisca = agora;
        }

        aplicarEstadoAtuadores(estadoAtivo, ledInvalidoLigado);
        vTaskDelayUntil(&xLastWakeTime, xPeriodo);
    }
}

void CRT_Init(void) {
}

void vAssertCalled(const char *pcFile, unsigned long ulLine) {
    (void)pcFile;
    (void)ulLine;
    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}

void vApplicationMallocFailedHook(void) {
    vAssertCalled(__FILE__, __LINE__);
}

void vApplicationTickHook(void) {
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
    (void)xTask;
    (void)pcTaskName;
    vAssertCalled(__FILE__, __LINE__);
}

void vApplicationIdleHook(void) {
}

int main(void) {
    vGalileoInitializeLegacyGPIO();
    vGalileoLegacyGPIOInitializationForLED();
    vGalileoInitializeGpioController();
    vInitializeGalileoSerialPort(GALILEO_ESP_UART_PORT);

    xMutexBus = xSemaphoreCreateMutex();
    xFilaEstados = xQueueCreate(1, sizeof(MensagemEstado_t));

    if (xMutexBus == NULL || xFilaEstados == NULL) {
        return -1;
    }

    inicializarAtuadores();

    xTaskCreate(vTaskRecepcaoUART, "TaskUART", 1024, NULL, tskIDLE_PRIORITY + 2, NULL);
    xTaskCreate(vTaskControleAtuadores, "TaskAtua", 1024, NULL, tskIDLE_PRIORITY + 3, NULL);

    vTaskStartScheduler();

    for (;;) {
    }
}