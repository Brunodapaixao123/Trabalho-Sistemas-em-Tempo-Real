#Monitor Cardiovascular em Tempo Real com ESP32 e FreeRTOS

Sistema embarcado de monitoramento e simulação de frequência cardíaca (BPM) e onda eletrocardiográfica (ECG) em tempo real, desenvolvido sobre a plataforma ESP32 com o sistema operacional de tempo real FreeRTOS.

O projeto realiza aquisição analógica ou síntese matemática de sinal cardiovascular, classificação automática em faixas operacionais, sinalização local por LEDs e buzzer, exibição em display LCD 16x2 e comunicação via monitor ou plotter serial. Este repositório reúne os códigos-fonte, a evolução arquitetural do sistema e as evidências experimentais que acompanham o artigo técnico no formato da Sociedade Brasileira de Computação (SBC).

#Evolução Arquitetural do Projeto

O desenvolvimento foi conduzido de forma incremental em três versões de protótipo, além de uma variante comparativa sem RTOS:

Protótipo v1 (Intel Galileo Gen 2 + FreeRTOS): implementação inicial em linguagem C no Eclipse utilizando expansores I/O PCAL9555A via barramento I2C. Validou o acionamento de LEDs, buzzer (junto ao LED vermelho) e heartbeat de tarefas, mas apresentou limitações críticas de hardware no sensor MAX30102 e bloqueio na inicialização do display LCD 16x2 devido ao roteamento interno por blocos MUX/SHIFT e latência I2C.

Protótipo v2 (Arquitetura Híbrida Galileo Gen 2 + ESP32): divisão de responsabilidades na qual o ESP32 assumiu o display LCD, o potenciômetro de BPM e a simulação de sinais, enquanto a Intel Galileo Gen 2 controlava os atuadores via ponte UART. O modelo evidenciou falhas de sincronização serial (retorno nulo 0x00, permanência em ESTADO_INVALIDO e caracteres inválidos associados à leitura via cartão SD).

Protótipo v3 (ESP32 Consolidado com FreeRTOS): unificação completa da aplicação em um único microcontrolador ESP32 executando FreeRTOS, eliminando acoplamentos externos e concentrando aquisição/simulação, processamento/atuação e exibição/serial com determinismo temporal.

Protótipo v3 sem FreeRTOS (millis()): implementação funcionalmente equivalente utilizando escalonamento cooperativo no loop(), desenvolvida para comparação arquitetural de preempção, contenção de recursos e previsibilidade temporal.

#Estrutura Sugerida do Repositório

prototipo-v1-galileo/ - Código inicial em C para Intel Galileo Gen 2
prototipo-v2-hibrido/ - Códigos da arquitetura distribuída (ESP32 + Galileo via UART)
prototipo-v3-freertos/ - Versão final consolidada no ESP32 com FreeRTOS
prototipo-v3-sem-freertos/ - Versão equivalente no ESP32 usando millis()
docs/ - Artigo SBC em LaTeX e diagramas
evidencias/ - Fotos de bancada, capturas do Serial Plotter e vídeos

#Hardware e Pinagem (Protótipo v3)

Lista de Componentes:

1x Placa de desenvolvimento ESP32 (ESP-WROOM-32)

1x Display LCD 16x2 (interface paralela de 4 bits)

2x Potenciômetros lineares de 10k: um para ajuste manual da frequência cardíaca (BPM) e outro para ajuste de luminosidade/contraste do display LCD 16x2

3x LEDs (Verde, Amarelo e Vermelho) com resistores de 330 ohms

1x Buzzer ativo

#Mapeamento de Pinos no ESP32:

Potenciômetro de BPM (10k): sinal analógico no GPIO 34 (entrada ADC1 de 12 bits, 0 a 4095).

Potenciômetro de LCD (10k): ajuste de iluminação/contraste do display LCD 16x2.

LED Verde: estado normal no GPIO 14 (saída digital).

LED Amarelo: estado de atenção no GPIO 12 (saída digital).

LED Vermelho: estado de alerta no GPIO 13 (saída digital).

Buzzer: alerta sonoro no GPIO 15 (pulsado em estado de alerta).

LCD 16x2: RS no GPIO 19, EN no GPIO 18 e D4, D5, D6, D7 nos GPIOs 27, 26, 25 e 33 (modo 4 bits, RW ligado ao GND).

#Arquitetura de Software (FreeRTOS vs. millis())

Na versão principal (Protótipo v3 com FreeRTOS), o sistema é dividido em três tarefas periódicas agendadas com vTaskDelayUntil, comunicando-se por filas de sobrescrita (xQueueOverwrite e xQueuePeek) e protegendo recursos compartilhados com mutexes (xMutexConfig e xMutexSerial):

TaskAq10ms: período de 10 ms (100 Hz), prioridade 4 (alta). Realiza a leitura do potenciômetro de BPM ou a geração matemática da onda ECG (pulsos gaussianos P, Q, R, S e T).

TaskProc100ms: período de 100 ms (10 Hz), prioridade 3 (média). Realiza a classificação de risco cardiovascular (G, Y, R) e o acionamento imediato dos LEDs e do buzzer.

TaskDisp500ms: período de 500 ms no LCD (2 Hz) e 30 ms no plotter (33,3 Hz), prioridade 2 (baixa). Atualiza o display LCD 16x2, lê comandos seriais e envia dados para o Monitor ou Plotter serial.

Na variante sem FreeRTOS, as mesmas rotinas são executadas de forma sequencial e cooperativa dentro do loop() por meio de verificações com millis(), dispensando pilhas separadas e primitivas do kernel, porém sem preempção formal entre tarefas.

#Regras de Classificação Operacional

A lógica de monitoramento avalia continuamente o valor ativo de batimentos por minuto (BPM) e aciona a sinalização correspondente:

Alerta (R): abaixo de 50 BPM ou a partir de 120 BPM. Exibe "Status: ALERTA!" no LCD, acende o LED Vermelho e pulsa o Buzzer a cada 100 ms.

Normal (G): de 50 BPM a 99 BPM. Exibe "Status: NORMAL" no LCD e acende o LED Verde.

Atenção (Y): de 100 BPM a 119 BPM. Exibe "Status: ATENCAO" no LCD e acende o LED Amarelo.

Nota: na extremidade inferior do potenciômetro de BPM (ADC = 0), a escala inicia em 55 BPM. Valores abaixo de 50 BPM (como 45 BPM) podem ser testados diretamente via comandos na porta serial.

#Como Compilar e Executar

Requisitos:

Arduino IDE (com suporte ao pacote esp32 by Espressif Systems) ou PlatformIO

Biblioteca padrão LiquidCrystal

Velocidade de comunicação serial (Baud Rate): 115200

#Passo a passo:

Monte o circuito no ESP32 seguindo a tabela de pinagem e os dois potenciômetros de 10k.

Abra o arquivo .ino ou main.cpp da pasta desejada (prototipo-v3-freertos ou prototipo-v3-sem-freertos).

Selecione a placa ESP32 Dev Module e a porta COM correspondente.

Compile e faça o upload do firmware para a placa.

Abra o Monitor Serial (115200 baud, terminação de linha Nova-linha ou Ambos NL e CR) ou o Serial Plotter da IDE.

#Comandos Seriais Disponíveis

O sistema aceita comandos em tempo real via porta serial para alternar entre fontes de sinal e modos de visualização:

pot: ativa o modo Potenciômetro (POT) e exibe valores em BPM no monitor.

bpm ou monitor: mantém o modo ativo e alterna a saída serial para texto (Monitor).

onda ou plotter: ativa o modo Síntese ECG (ECG) e envia pontos da onda para o Serial Plotter.

modo: alterna rapidamente entre a visualização de texto (BPM) e onda (Plotter).

10 a 240 (exemplos: 45, 90, 130): ativa o modo Valor Fixo (FIX) na frequência em BPM informada.

0.1 a 4.0 (exemplo: 1.5): ativa o modo Síntese ECG ajustando a frequência cardíaca em Hertz (Hz).

Evidências Experimentais

Ensaios de Onda ECG: registros capturados no Serial Plotter em 45, 60, 90 e 120 BPM, demonstrando a preservação da morfologia do complexo QRS e a variação proporcional do intervalo R-R.

Demonstração em Bancada: fotos da montagem física e vídeos de operação completa disponíveis na pasta evidencias (e nos links referenciados no artigo).

#Autores

Bruno da Paixão Paula - Engenharia de Controle e Automação (UFOP)

Felipe Vieira Arcanjo Freitas - Engenharia de Controle e Automação (UFOP)

João Paulo Rocha Andrade - Engenharia de Controle e Automação (UFOP)

Lucas James Allison Rodrigues - Engenharia de Controle e Automação (UFOP)

Ricardo Maroca de Avelar Rivelli de Oliveira - Engenharia de Controle e Automação (UFOP)