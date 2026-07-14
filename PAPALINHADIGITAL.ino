#include <Arduino.h>

// ------------------------------------------------------------------
//                  1. DEFINIÇÕES DE HARDWARE E PINOS
// ------------------------------------------------------------------

// Pinos dos Sensores atualizados conforme o PDF (SL4-SL12 e SL1-SL3) 
int sensores[15] = {36, 39, 34, 35, 32, 33, 25, 26, 27, 14, 12, 13, 15, 2, 4}; 
const int numeroSensores = 15;

// Pinos do Driver de Motor (Atualizados: IN1=18, IN2=19, IN3=21, IN4=22) 
const int AIN1 = 18;     // Motor Esquerdo: Frente/PWM
const int AIN2 = 19;     // Motor Esquerdo: Trás
const int BIN1 = 21;     // Motor Direito: Frente/PWM
const int BIN2 = 22;     // Motor Direito: Trás

// Pino de Ativação (START) identificado no PDF 
const int PINO_START = 23; 

// ------------------------------------------------------------------
//                  2. VARIÁVEIS DE CONTROLE E PID
// ------------------------------------------------------------------

// Como agora usamos sinal DIGITAL, o threshold é usado apenas na leitura inicial
const int SENSOR_THRESHOLD = 1500; 

double kp = 25.0;  
double ki = 0.0;   
double kd = 6.0;   
double bspeed = 20.0; 

// Variáveis de Estado
int leituraSensorDigital[15]; 
double posin = 0.0;
double erroAnterior = 0.0;
double integral = 0.0;
unsigned long tempoAnterior = 0;
const double setpoint = 7.0; // Centro dos 15 sensores (índice 7)

// ------------------------------------------------------------------
//                  3. FUNÇÕES DE MOVIMENTO
// ------------------------------------------------------------------

void motor_esquerdo(double veloc, bool frente) {
    int v = constrain(abs(veloc), 0, 255);
    if (frente) {
        analogWrite(AIN1, v);
        digitalWrite(AIN2, LOW);
    } else {
        digitalWrite(AIN1, LOW);
        analogWrite(AIN2, v);
    }
}

void motor_direito(double veloc, bool frente) {
    int v = constrain(abs(veloc), 0, 255);
    if (frente) {
        analogWrite(BIN1, v);
        digitalWrite(BIN2, LOW);
    } else {
        digitalWrite(BIN1, LOW);
        analogWrite(BIN2, v);
    }
}

// ------------------------------------------------------------------
//                  4. PROCESSAMENTO DIGITAL E PID
// ------------------------------------------------------------------

void lerSensoresDigitais() {
    for (int i = 0; i < numeroSensores; i++) {
        // Converte a leitura analógica em 0 (Preto/Linha) ou 1 (Branco/Fundo) 
        leituraSensorDigital[i] = (analogRead(sensores[i]) < SENSOR_THRESHOLD) ? 0 : 1;
    }
}

double calcularPosicaoDigital() {
    double somaPonderada = 0;
    int sensoresNaLinha = 0;

    for (int i = 0; i < numeroSensores; i++) {
        if (leituraSensorDigital[i] == 0) { // Se detectar PRETO
            somaPonderada += i;
            sensoresNaLinha++;
        }
    }

    if (sensoresNaLinha > 0) {
        return somaPonderada / sensoresNaLinha;
    } else {
        return setpoint; // Se perder a linha, mantém o centro ou use lógica de último erro
    }
}

double calcularPID(double posicaoAtual) {
    unsigned long agora = millis();
    double dt = (agora - tempoAnterior) / 1000.0;
    if (dt <= 0) dt = 0.001;
    tempoAnterior = agora;

    double erro = setpoint - posicaoAtual;
    integral += erro * dt;
    double derivativa = (erro - erroAnterior) / dt;
    erroAnterior = erro;

    return (kp * erro) + (ki * integral) + (kd * derivativa);
}

// ------------------------------------------------------------------
//                  5. SETUP E LOOP
// ------------------------------------------------------------------

void setup() {
    Serial.begin(115200);
    
    // Configuração de Saídas
    pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
    pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
    pinMode(PINO_START, INPUT_PULLDOWN);

    // Configuração de Entradas (Sensores)
    for (int i = 0; i < numeroSensores; i++) {
        pinMode(sensores[i], INPUT);
    }

    Serial.println("Robô Digital Pronto. Aguardando START (GPIO 23)...");
    while(digitalRead(PINO_START) == LOW) { delay(10); } // Aguarda botão 
    Serial.println("Missão Iniciada!");
    tempoAnterior = millis();
}

void loop() {
    // 1. Leitura e Conversão Digital
    lerSensoresDigitais();
    
    // 2. Cálculo de Posição e PID
    posin = calcularPosicaoDigital();
    double correcao = calcularPID(posin);

    // 3. Controle dos Motores
    motor_esquerdo(bspeed + correcao, true);
    motor_direito(bspeed - correcao, true);

    // 4. Condição de Parada (Exemplo: Todos os sensores no preto)
    int totalPreto = 0;
    for(int i=0; i<numeroSensores; i++) if(leituraSensorDigital[i] == 0) totalPreto++;
    
    if(totalPreto >= 14) { 
        motor_esquerdo(0, true);
        motor_direito(0, true);
        while(true); // Fim de prova
    }
}