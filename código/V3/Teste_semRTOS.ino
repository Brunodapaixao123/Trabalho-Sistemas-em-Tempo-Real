#include <Arduino.h>
#include <LiquidCrystal.h>
#include <math.h>
#include <stdlib.h>

// LCD 16x2 (modo 4 bits, RW no GND)
LiquidCrystal lcd(19, 18, 27, 26, 25, 33);

// Entradas e atuadores no ESP32
constexpr int PIN_POT_BPM      = 34; // ADC1 (somente entrada, 0..4095)
constexpr int PIN_LED_VERDE    = 14;
constexpr int PIN_LED_AMARELO  = 12;
constexpr int PIN_LED_VERMELHO = 13;
constexpr int PIN_BUZZER       = 15;

// Faixa do potenciometro (ADC 12 bits no ESP32: 0..4095)
constexpr int LEITURA_MIN_ADC      = 0;
constexpr int LEITURA_MED_ADC      = 2048;
constexpr int LEITURA_MAX_ADC      = 4095;
constexpr int MARGEM_RUIDO_POT     = 6;

constexpr float BPM_MINIMO_NORMAL  = 55.0f;
constexpr float BPM_MEDIO_ALERTA   = 100.0f;
constexpr float BPM_MAXIMO_CUIDADO = 160.0f;

// Limites da onda ECG e do eixo Y no Serial Plotter
constexpr float LIMITE_INFERIOR_EIXO_Y = -0.50f;
constexpr float LIMITE_SUPERIOR_EIXO_Y =  1.60f;

// Tempos solicitados:
// - Aquisicao: 10 ms (100 Hz)
// - Processamento e atuacao: 100 ms (10 Hz)
// - Exibicao (LCD): 500 ms (2 Hz)
constexpr uint32_t PERIODO_AQUISICAO_MS     = 10;
constexpr uint32_t PERIODO_PROCESSAMENTO_MS = 100;
constexpr uint32_t PERIODO_EXIBICAO_MS      = 500;
constexpr uint32_t PERIODO_PLOTTER_MS       = 30;

enum ModoSimulacao : uint8_t {
  MODO_POT  = 0,
  MODO_FIXO = 1,
  MODO_ONDA = 2
};

typedef struct {
  int bpm;
  float valorOndaEcg;
  bool completouCiclo;
} AmostraBrutaMsg_t;

typedef struct {
  int bpm;
  char estado;          // 'R' (<50 ou >=120), 'G' (50..99), 'Y' (100..119)
  float valorOndaEcg;
  bool completouCiclo;
} EstadoProcessadoMsg_t;

static ModoSimulacao modoAtual = MODO_POT;
static bool mostrarApenasBpm = true; // true = Monitor (BPM), false = Plotter (Onda ECG)
static bool atualizarBpmAgora = true;

static int ultimaLeituraPot = -1000;
static float bpmPotAtual = 72.0f;
static float bpmFixoAlvo = 80.0f;
static float frequenciaBatimentosHz = 1.2f; // 1.2 Hz = 72 BPM
static float faseCicloAtual = 0.0f;
static String textoRecebidoSerial = "";

static AmostraBrutaMsg_t ultimaAmostra = { 72, 0.0f, true };
static EstadoProcessadoMsg_t ultimoProcessado = { 72, 'G', 0.0f, true };
static bool pulsoBuzzer = false;

static uint32_t ultimoMsAquisicao = 0;
static uint32_t ultimoMsProcessamento = 0;
static uint32_t ultimoMsLcd = 0;
static uint32_t ultimoMsSerialMonitor = 0;
static uint32_t ultimoMsPlotter = 0;

static void escreverLinhaLCD(uint8_t linha, const char* texto) {
  lcd.setCursor(0, linha);
  uint8_t col = 0;

  while (texto[col] != '\0' && col < 16) {
    lcd.print(texto[col]);
    col++;
  }

  while (col < 16) {
    lcd.print(' ');
    col++;
  }
}

static float calcularPulsoGaussiano(float posicao, float centro, float largura, float amplitude) {
  float distanciaAoCentro = posicao - centro;
  float expoente = -(distanciaAoCentro * distanciaAoCentro) / (2.0f * largura * largura);
  return amplitude * expf(expoente);
}

// Soma ondas P, Q, R, S e T com pico R alto e estreito e onda T mais baixa
static float gerarOndaEcg(float fase) {
  float ondaP = calcularPulsoGaussiano(fase, 0.18f, 0.030f,  0.20f);
  float ondaQ = calcularPulsoGaussiano(fase, 0.35f, 0.015f, -0.18f);
  float ondaR = calcularPulsoGaussiano(fase, 0.39f, 0.022f,  1.45f);
  float ondaS = calcularPulsoGaussiano(fase, 0.43f, 0.016f, -0.28f);
  float ondaT = calcularPulsoGaussiano(fase, 0.68f, 0.055f,  0.32f);

  return ondaP + ondaQ + ondaR + ondaS + ondaT;
}

static float calcularBpmPeloPotenciometro(int leituraAdc) {
  if (leituraAdc < LEITURA_MIN_ADC) leituraAdc = LEITURA_MIN_ADC;
  if (leituraAdc > LEITURA_MAX_ADC) leituraAdc = LEITURA_MAX_ADC;

  if (leituraAdc <= LEITURA_MED_ADC) {
    float proporcao = static_cast<float>(leituraAdc - LEITURA_MIN_ADC) /
                      static_cast<float>(LEITURA_MED_ADC - LEITURA_MIN_ADC);
    return BPM_MINIMO_NORMAL + proporcao * (BPM_MEDIO_ALERTA - BPM_MINIMO_NORMAL);
  } else {
    float proporcao = static_cast<float>(leituraAdc - LEITURA_MED_ADC) /
                      static_cast<float>(LEITURA_MAX_ADC - LEITURA_MED_ADC);
    return BPM_MEDIO_ALERTA + proporcao * (BPM_MAXIMO_CUIDADO - BPM_MEDIO_ALERTA);
  }
}

static void atualizarFrequenciaPeloPotenciometro() {
  int leituraAtual = analogRead(PIN_POT_BPM);

  if (ultimaLeituraPot < 0 || abs(leituraAtual - ultimaLeituraPot) >= MARGEM_RUIDO_POT) {
    ultimaLeituraPot = leituraAtual;
    bpmPotAtual = calcularBpmPeloPotenciometro(leituraAtual);

    if (modoAtual == MODO_POT) {
      frequenciaBatimentosHz = bpmPotAtual / 60.0f;
      atualizarBpmAgora = true;
    }
  }
}

static int obterBpmAtivo() {
  switch (modoAtual) {
    case MODO_POT:
      return static_cast<int>(lroundf(bpmPotAtual));
    case MODO_FIXO:
      return static_cast<int>(lroundf(bpmFixoAlvo));
    case MODO_ONDA:
      return static_cast<int>(lroundf(frequenciaBatimentosHz * 60.0f));
    default:
      return static_cast<int>(lroundf(bpmPotAtual));
  }
}

static char classificarEstado(int bpm) {
  if (bpm < 50 || bpm >= 120) {
    return 'R';
  } else if (bpm < 100) {
    return 'G';
  } else {
    return 'Y';
  }
}

static const char* siglaModo(ModoSimulacao modo) {
  switch (modo) {
    case MODO_POT:  return "POT";
    case MODO_FIXO: return "FIX";
    case MODO_ONDA: return "ECG";
    default:        return "POT";
  }
}

static const char* prefixoModoSerial(ModoSimulacao modo) {
  switch (modo) {
    case MODO_POT:  return "pot";
    case MODO_FIXO: return "fix";
    case MODO_ONDA: return "ecg";
    default:        return "pot";
  }
}

static void logSerial(const char* msg) {
  Serial.println(msg);
}

static void processarComandoSerial(String comando) {
  comando.trim();
  comando.toLowerCase();
  if (comando.length() == 0) return;

  if (comando == "bpm" || comando == "monitor") {
    mostrarApenasBpm = true;
    atualizarBpmAgora = true;
    logSerial("Saida: BPM (Monitor)");
    return;
  }

  if (comando == "onda" || comando == "plotter") {
    modoAtual = MODO_ONDA;
    mostrarApenasBpm = false;
    atualizarBpmAgora = true;
    return;
  }

  if (comando == "modo") {
    mostrarApenasBpm = !mostrarApenasBpm;
    if (mostrarApenasBpm) {
      atualizarBpmAgora = true;
      logSerial("Saida: BPM (Monitor)");
    }
    return;
  }

  if (comando == "pot") {
    modoAtual = MODO_POT;
    mostrarApenasBpm = true;
    ultimaLeituraPot = -1000;
    atualizarFrequenciaPeloPotenciometro();
    atualizarBpmAgora = true;
    logSerial("Modo: POTENCIOMETRO");
    return;
  }

  float valorDigitado = comando.toFloat();

  if (valorDigitado >= 10.0f && valorDigitado <= 240.0f) {
    modoAtual = MODO_FIXO;
    mostrarApenasBpm = true;
    bpmFixoAlvo = valorDigitado;
    frequenciaBatimentosHz = bpmFixoAlvo / 60.0f;
    atualizarBpmAgora = true;

    char buf[56];
    snprintf(buf, sizeof(buf), "Modo: FIXO %.1f BPM", bpmFixoAlvo);
    logSerial(buf);
    return;
  }

  if (valorDigitado >= 0.1f && valorDigitado < 10.0f && valorDigitado <= 4.0f) {
    modoAtual = MODO_ONDA;
    frequenciaBatimentosHz = valorDigitado;
    atualizarBpmAgora = true;

    if (mostrarApenasBpm) {
      char buf[56];
      snprintf(buf, sizeof(buf), "Freq ECG: %.2f Hz (%.0f BPM)",
               frequenciaBatimentosHz, frequenciaBatimentosHz * 60.0f);
      logSerial(buf);
    }
  }
}

static void lerPortaSerial() {
  while (Serial.available() > 0) {
    char caractereLido = static_cast<char>(Serial.read());
    if (caractereLido == '\n' || caractereLido == '\r') {
      if (textoRecebidoSerial.length() > 0) {
        processarComandoSerial(textoRecebidoSerial);
        textoRecebidoSerial = "";
      }
    } else {
      textoRecebidoSerial += caractereLido;
    }
  }
}

static void inicializarAtuadoresEsp() {
  pinMode(PIN_LED_VERDE, OUTPUT);
  pinMode(PIN_LED_AMARELO, OUTPUT);
  pinMode(PIN_LED_VERMELHO, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);

  digitalWrite(PIN_LED_VERDE, LOW);
  digitalWrite(PIN_LED_AMARELO, LOW);
  digitalWrite(PIN_LED_VERMELHO, LOW);
  digitalWrite(PIN_BUZZER, LOW);
}

static void aplicarEstadoAtuadoresEsp(char estado, bool ligarBuzzer) {
  digitalWrite(PIN_LED_VERDE, LOW);
  digitalWrite(PIN_LED_AMARELO, LOW);
  digitalWrite(PIN_LED_VERMELHO, LOW);
  digitalWrite(PIN_BUZZER, LOW);

  if (estado == 'G') {
    digitalWrite(PIN_LED_VERDE, HIGH);
  } else if (estado == 'Y') {
    digitalWrite(PIN_LED_AMARELO, HIGH);
  } else {
    digitalWrite(PIN_LED_VERMELHO, HIGH);
    digitalWrite(PIN_BUZZER, ligarBuzzer ? HIGH : LOW);
  }
}

// 1) Aquisicao a cada 10 ms
static void executarAquisicao10ms() {
  const float dtSeg = PERIODO_AQUISICAO_MS / 1000.0f;

  atualizarFrequenciaPeloPotenciometro();

  faseCicloAtual += frequenciaBatimentosHz * dtSeg;
  bool completouCiclo = false;
  while (faseCicloAtual >= 1.0f) {
    faseCicloAtual -= 1.0f;
    completouCiclo = true;
  }

  int bpmAtivo = obterBpmAtivo();
  float ondaAtual = gerarOndaEcg(faseCicloAtual);
  bool forcarBpm = atualizarBpmAgora;
  if (completouCiclo || forcarBpm) {
    atualizarBpmAgora = false;
  }

  ultimaAmostra = {
    bpmAtivo,
    ondaAtual,
    completouCiclo || forcarBpm
  };
}

// 2) Processamento e atuacao a cada 100 ms
static void executarProcessamentoAtuacao100ms() {
  char estado = classificarEstado(ultimaAmostra.bpm);
  if (estado == 'R') {
    pulsoBuzzer = !pulsoBuzzer;
  } else {
    pulsoBuzzer = false;
  }

  aplicarEstadoAtuadoresEsp(estado, pulsoBuzzer);

  ultimoProcessado = {
    ultimaAmostra.bpm,
    estado,
    ultimaAmostra.valorOndaEcg,
    ultimaAmostra.completouCiclo
  };
}

// 3) Exibicao no LCD a cada 500 ms
static void executarExibicaoLcd500ms() {
  char buf0[17];
  snprintf(buf0, sizeof(buf0), "%s BPM:%d", siglaModo(modoAtual), ultimoProcessado.bpm);

  escreverLinhaLCD(0, buf0);
  if (ultimoProcessado.estado == 'G') {
    escreverLinhaLCD(1, "Status: NORMAL");
  } else if (ultimoProcessado.estado == 'Y') {
    escreverLinhaLCD(1, "Status: ATENCAO");
  } else {
    escreverLinhaLCD(1, "Status: ALERTA!");
  }
}

// 4) Saida serial em modo Monitor (500 ms) ou Plotter (30 ms)
static void executarSaidaSerial() {
  uint32_t agora = millis();

  if (mostrarApenasBpm) {
    if ((agora - ultimoMsSerialMonitor) >= PERIODO_EXIBICAO_MS) {
      ultimoMsSerialMonitor = agora;
      char serialBuf[32];
      snprintf(serialBuf, sizeof(serialBuf), "%s bpm: %d",
               prefixoModoSerial(modoAtual), ultimoProcessado.bpm);
      Serial.println(serialBuf);
    }
  } else {
    if ((agora - ultimoMsPlotter) >= PERIODO_PLOTTER_MS) {
      ultimoMsPlotter = agora;
      Serial.print(ultimaAmostra.valorOndaEcg, 3);
      Serial.print(",");
      Serial.print(LIMITE_INFERIOR_EIXO_Y, 2);
      Serial.print(",");
      Serial.println(LIMITE_SUPERIOR_EIXO_Y, 2);
    }
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_POT_BPM, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_POT_BPM, ADC_11db);

  inicializarAtuadoresEsp();

  delay(400);
  lcd.begin(16, 2);
  delay(50);
  lcd.clear();
  delay(20);
  escreverLinhaLCD(0, "Monitor ECG");
  escreverLinhaLCD(1, "10ms/100ms/500ms");
  delay(400);

  atualizarFrequenciaPeloPotenciometro();
  int bpmInicial = obterBpmAtivo();
  char estInicial = classificarEstado(bpmInicial);

  ultimaAmostra = { bpmInicial, 0.0f, true };
  ultimoProcessado = { bpmInicial, estInicial, 0.0f, true };

  uint32_t inicio = millis();
  ultimoMsAquisicao = inicio;
  ultimoMsProcessamento = inicio;
  ultimoMsLcd = inicio;
  ultimoMsSerialMonitor = inicio;
  ultimoMsPlotter = inicio;

  executarExibicaoLcd500ms();
}

void loop() {
  lerPortaSerial();

  uint32_t agora = millis();

  if ((agora - ultimoMsAquisicao) >= PERIODO_AQUISICAO_MS) {
    ultimoMsAquisicao = agora;
    executarAquisicao10ms();
  }

  if ((agora - ultimoMsProcessamento) >= PERIODO_PROCESSAMENTO_MS) {
    ultimoMsProcessamento = agora;
    executarProcessamentoAtuacao100ms();
  }

  if ((agora - ultimoMsLcd) >= PERIODO_EXIBICAO_MS) {
    ultimoMsLcd = agora;
    executarExibicaoLcd500ms();
  }

  executarSaidaSerial();
}