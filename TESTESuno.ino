#include <Arduino.h>

// ------------------------------------------------------------------
//                  1. DEFINIÇÕES DE HARDWARE (ATUALIZADO)
// ------------------------------------------------------------------

// Pinos dos Sensores
// 
int sensores[3] = {, 39}; 
const int numeroSensores = 2;

// Pinos do Driver de Motor conforme mapeamento IN1-IN4 do PDF
// 
const int AIN1 = 18; // Motor Esquerdo: IN1 (Frente/PWM)
const int AIN2 = 19; // Motor Esquerdo: IN2 (Trás)
const int BIN1 = 21; // Motor Direito:  IN3 (Frente/PWM)
const int BIN2 = 22; // Motor Direito:  IN4 (Trás)

// Variáveis de Controle
int vel_teste = 150; 
bool modo_sensor = false; 
int SENSOR_THRESHOLD = 1500; 

// Variáveis de Calibração
int min_leitura_global = 4095; 
int max_leitura_global = 0; 

// ------------------------------------------------------------------
//                  2. FUNÇÕES DE CONTROLE E CALIBRAÇÃO
// ------------------------------------------------------------------

void pararMotores() {
    analogWrite(AIN1, 0);
    digitalWrite(AIN2, LOW);
    analogWrite(BIN1, 0);
    digitalWrite(BIN2, LOW);
}

void andar(int vel_e, int vel_d) {
    // Motor Esquerdo
    if (vel_e >= 0) { 
        analogWrite(AIN1, abs(vel_e)); 
        digitalWrite(AIN2, LOW); 
    } else { 
        digitalWrite(AIN1, LOW); 
        analogWrite(AIN2, abs(vel_e)); 
    } 

    // Motor Direito
    if (vel_d >= 0) { 
        analogWrite(BIN1, abs(vel_d)); 
        digitalWrite(BIN2, LOW); 
    } else { 
        digitalWrite(BIN1, LOW); 
        analogWrite(BIN2, abs(vel_d)); 
    } 
}

void CalibrarSensores() {
    Serial.println("\n--- INÍCIO DA CALIBRAÇÃO ---");
    pararMotores();
    delay(500);

    // FASE 1: BRANCO
    Serial.println(">> COLOQUE TODOS OS SENSORES NO BRANCO (FUNDO DA PISTA)");
    Serial.println(">> Digite qualquer tecla e ENTER para iniciar...");
    while (Serial.available() == 0) { delay(100); }
    Serial.readString(); 

    Serial.println("Medindo Branco...");
    max_leitura_global = 0; 
    for (int k = 0; k < 1000; k++) {
        for (int i = 0; i < numeroSensores; i++) {
            int leitura = analogRead(sensores[i]);
            if (leitura > max_leitura_global) max_leitura_global = leitura;
        }
        delay(1);
    }
    
    // FASE 2: PRETO
    Serial.println(">> COLOQUE TODOS OS SENSORES NO PRETO (LINHA)");
    Serial.println(">> Digite qualquer tecla e ENTER para iniciar...");
    while (Serial.available() == 0) { delay(100); }
    Serial.readString(); 
    
    Serial.println("Medindo Preto...");
    min_leitura_global = 4095;
    for (int k = 0; k < 1000; k++) {
        for (int i = 0; i < numeroSensores; i++) {
            int leitura = analogRead(sensores[i]);
            if (leitura < min_leitura_global) min_leitura_global = leitura;
        }
        delay(1); 
    }

    SENSOR_THRESHOLD = (min_leitura_global + max_leitura_global) / 2;
    Serial.println("\n--- CALIBRAÇÃO CONCLUÍDA ---");
    Serial.print("THRESHOLD CALCULADO: "); Serial.println(SENSOR_THRESHOLD);
}

// ------------------------------------------------------------------
//                  3. SETUP E LOOP
// ------------------------------------------------------------------

void setup() {
    Serial.begin(115200); 
    delay(2000); 

    // Configuração dos Motores (Pinos conforme PDF)
    pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
    pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);

    // Sensores
    for(int i = 0; i < numeroSensores; i++){
        pinMode(sensores[i], INPUT);
    }
    
    Serial.println("Hardware Test (Pinos Atualizados) OK.");
    Serial.println("Comandos: [F,T,D,E,P] Movimento | [S] Sensores | [C] Calibrar | [V(0-255)] Velocidade");
    pararMotores(); 
}

void loop() {
    if (modo_sensor) {
        Serial.print("Limiar ["); Serial.print(SENSOR_THRESHOLD); Serial.print("]: "); 
        for (int i = 0; i < numeroSensores; i++) {
            int leitura = analogRead(sensores[i]); 
            int bit = (leitura < SENSOR_THRESHOLD) ? 0 : 1;
            Serial.print(bit); Serial.print("("); Serial.print(leitura); Serial.print(") ");
        }
        Serial.println();
        delay(1000); 
    }

    if (Serial.available()) {
        String input = Serial.readStringUntil('\n');
        input.trim();
        if (input.length() == 0) return;
        
        char comando = toupper(input.charAt(0));
        if (modo_sensor && comando != 'S' && comando != 'C') modo_sensor = false;

        switch (comando) {
            case 'F': andar(vel_teste, vel_teste); break;
            case 'T': andar(-vel_teste, -vel_teste); break;
            case 'D': andar(vel_teste, -vel_teste); break;
            case 'E': andar(-vel_teste, vel_teste); break;
            case 'P': pararMotores(); break;
            case 'V': 
                vel_teste = input.substring(1).toInt();
                Serial.print("Velocidade: "); Serial.println(vel_teste);
                break;
            case 'S': modo_sensor = !modo_sensor; break;
            case 'C': CalibrarSensores(); break;
        }
    }
}