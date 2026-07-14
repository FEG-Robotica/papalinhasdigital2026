#include <Arduino.h>

// ------------------------------------------------------------------
//                  1. DEFINIÇÕES DE HARDWARE E PINOS
// ------------------------------------------------------------------

// --- PINOS DOS SENSORES ---
int sensores[15] = {13, 12, 14, 27, 26, 25, 33, 32, 34, 35, 36, 39, 15, 2, 4}; 

// --- PINOS DO DRIVER DE MOTOR (4 pinos de direção/PWM) ---
const int AIN1 = 5;      
const int AIN2 = 17;     
const int BIN1 = 21;     
const int BIN2 = 22;
const int start = 16;

// Lista de pinos em uso (AGORA INCLUI O PINO 16)
const int pinos_usados[] = {
    13, 12, 14, 27, 26, 25, 33, 32, 34, 35, 36, 39, 15, 2, 4, // Sensores
    5, 17, 21, 22, // Motores
    16 // PINO START
};
const int num_pinos_usados = sizeof(pinos_usados) / sizeof(pinos_usados[0]);


// ------------------------------------------------------------------
//                  2. VARIÁVEIS GLOBAIS DE CONTROLE E PID
// ------------------------------------------------------------------

// --- Variáveis Simples e de Calibração ---
const int numeroSensores = sizeof(sensores) / sizeof(int); 
const double setpoint = (numeroSensores / 2.0) - 0.5;
const int SENSOR_THRESHOLD = 1500; // AJUSTE AQUI: Limite ideal encontrado nos testes.

double kp = 25.0;  
double ki = 0.0;   
double kd = 6.0;   
double correcaoPD = 30.0; 
double correcaoPE = -10.0; 
double bspeed = 20.0; // Velocidade base para curvas
double retaAumentoP = 10.0; // Aumento percentual na reta
int QuantidadeFitas = 12; 

int leituraSensorAnalogico[15]; 
int leituraSensorDigital[15];   

// --- Variáveis de Estado ---
double posin = 0.0;
double pid = 0.0;
double erro = 0.0;
double erroProximo = 0.0;
double P = 0.0; 
double I = 0.0; 
double D = 0.0;
double tempoAtual = 0.0; 
double tempoProximo = 0.0; 
double dt = 0.0; 
int leituraBranca = 0;   
int leituraTotal = 0;    
int leituraMarcaCurva = 0; 
int Curva = 0; 
int i = 0;


// ------------------------------------------------------------------
//                  3. FUNÇÕES DE LIMPEZA E MOVIMENTO
// ------------------------------------------------------------------

/**
 * @brief Configura todos os pinos GPIO não utilizados para INPUT_PULLDOWN (LOW).
 */
void limparPinosNaoUtilizados() {
    bool usado;
    for (int pino = 0; pino <= 39; pino++) {
        usado = false;
        for (int j = 0; j < num_pinos_usados; j++) {
            if (pino == pinos_usados[j]) {
                usado = true;
                break;
            }
        }
        // Ignora pinos 1 e 3 (pode causar problemas no boot do ESP32)
        if (!usado && pino != 1 && pino != 3) {
             pinMode(pino, INPUT_PULLDOWN);
        }
    }
}

void motor_direito(double veloc, bool direcao_frente) 
{
    if (direcao_frente) {
        analogWrite(BIN1, abs(veloc)); 
        digitalWrite(BIN2, LOW);       
    } else {
        digitalWrite(BIN1, LOW);       
        analogWrite(BIN2, abs(veloc)); 
    }
}

void motor_esquerdo(double veloc, bool direcao_frente) 
{
    if (direcao_frente) {
        analogWrite(AIN1, abs(veloc)); 
        digitalWrite(AIN2, LOW);       
    } else {
        digitalWrite(AIN1, LOW);       
        analogWrite(AIN2, abs(veloc)); 
    }
}

void mover_motor(double PID, double correcaoPD, double correcaoPE, double aumento)
{
    double vel_base = IdentificarCurvas(aumento);
    double fatorD = (1.0 + (correcaoPD / 100.0));
    double fatorE = (1.0 + (correcaoPE / 100.0)); 
    
    double vel_E, vel_D;
    double correcao_total = PID;

    if (correcao_total == 0.0) {
        vel_E = vel_base * fatorE;
        vel_D = vel_base * fatorD;
    } 
    else if (correcao_total < 0.0) { 
        vel_E = (vel_base + correcao_total) * fatorE; 
        vel_D = (vel_base - correcao_total) * fatorD; 
    } 
    else { 
        vel_E = (vel_base - correcao_total) * fatorE; 
        vel_D = (vel_base + correcao_total) * fatorD; 
    }
    
    vel_E = constrain(vel_E, 0, 255);
    vel_D = constrain(vel_D, 0, 255);
    
    motor_esquerdo(vel_E, true);
    motor_direito(vel_D, true);
}


// ------------------------------------------------------------------
//                  4. FUNÇÕES DE LEITURA E POSIÇÃO
// ------------------------------------------------------------------

/**
 * @brief Realiza a leitura analógica e digitaliza os valores usando o limiar.
 */
void Sensores(int numeroSensores)
{
    for (i = 0; i < numeroSensores ; i++)
    {
        // LER O VALOR ANALÓGICO BRUTO
        leituraSensorAnalogico[i] = analogRead(sensores[i]);

        // DIGITALIZAR USANDO O LIMIAR (THRESHOLD)
        // Lógica: Se a leitura for MENOR que o limite, é PRETO (0).
        if (leituraSensorAnalogico[i] < SENSOR_THRESHOLD) 
        { 
            leituraSensorDigital[i] = 0; // PRETO (Linha)
        }
        else 
        { 
            leituraSensorDigital[i] = 1; // BRANCO (Fundo)
        }
    }
}

double posicao(int numeroSensores) 
{
    double pos_ponderada = 0.0;
    double sensores_ligados = 0.0;
    
    for (int i = 0; i < numeroSensores; i++)
    {
        // Se o sensor estiver na linha (PRETO = 0), ele é levado em consideração.
        if (leituraSensorDigital[i] == 0) 
        {
            pos_ponderada += i;
            sensores_ligados += 1.0;
        }
    }
    
    if (sensores_ligados != 0.0)
    {
        return pos_ponderada / sensores_ligados;
    }
    else
    { 
        return 0.0; 
    }
}


// ------------------------------------------------------------------
//                  5. FUNÇÕES DE PID, CURVA E PARADA
// ------------------------------------------------------------------

double PID(double kp, double ki, double kd, double posin, double setpoint){
    tempoAtual = millis();
    dt = (tempoAtual - tempoProximo) / 1000.0;
    tempoProximo = tempoAtual; 

    erro = setpoint - posin; 
    double de = erro - erroProximo; 
    erroProximo = erro;

    P = kp * erro; 
    I += ki * (erro * dt); 
    D = kd * (de / dt); 

    pid = P + I + D;
    return pid;
}

double IdentificarCurvas(double aumento) {
    double VelocReta = bspeed * (1.0 + (aumento / 100.0));
    
    if (leituraSensorDigital[0] == 1) { 
        leituraMarcaCurva++;
    }
    
    if (leituraMarcaCurva > 0) {
        Curva++;
        leituraMarcaCurva = 0;
    }

    if (Curva % 2 == 0) {
        Curva = 0;
        return VelocReta; 
    } 
    else {
        return bspeed; 
    }
}

void pararCircuito(int QuantidadeFitas)
{
    int sensor_dir_idx = numeroSensores - 1; 

    if (leituraSensorDigital[sensor_dir_idx] == 1) {
        leituraBranca++;
    }

    if ((leituraSensorDigital[sensor_dir_idx] == 0) && (leituraBranca > 0)) {
        leituraTotal++;
        leituraBranca = 0; 
    }

    if (leituraTotal == QuantidadeFitas) {
        delay(700);
        while(true) {
            motor_esquerdo(0, true);
            motor_direito(0, true);
        }
    }
}


// ------------------------------------------------------------------
//                  6. SETUP E LOOP PRINCIPAL
// ------------------------------------------------------------------

void setup() { 
    // 1. INICIALIZAÇÃO SERIAL
    Serial.begin(115200); 
    delay(3000); 

    Serial.println("\n--- INICIO DO PROGRAMA ---");
    
    // 2. LIMPEZA DE PINOS NÃO UTILIZADOS
    limparPinosNaoUtilizados(); 

    // 3. CONFIGURAÇÃO DE HARDWARE
    Serial.println("Configurando pinos de motores...");
    
    // Configura o pino START
    pinMode(start, INPUT_PULLDOWN);

    // Configura PullDown e depois OUTPUT para motores
    pinMode(AIN1, INPUT_PULLDOWN); pinMode(AIN2, INPUT_PULLDOWN);
    pinMode(BIN1, INPUT_PULLDOWN); pinMode(BIN2, INPUT_PULLDOWN);
    delay(50); 
    
    pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
    pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);

    // Configuração dos Pinos dos Sensores
    Serial.println("Configurando pinos de sensores...");
    for(i = 0; i < numeroSensores; i++){
        pinMode(sensores[i], INPUT);
    }
    
    Serial.println("Configuracao de Hardware OK.");
    Serial.println("AGUARDANDO SINAL DE START...");
}

void loop() {
    
    // *** LÓGICA DE BLOQUEIO ATÉ O START ***
    // Se o pino START estiver LOW, mantém o robô parado.
    while(digitalRead(start) == 0) {
        motor_esquerdo(0, true);
        motor_direito(0, true);
        //Serial.print(digitalRead(start));
        // mas muitas vezes não é necessário para esta lógica simples.
    }
    
    // Uma vez que o 'start' é HIGH, o robô segue a missão.
    
    /*-------------------- Leituras e Parada ----------------------------*/
    pararCircuito(QuantidadeFitas); 
    Sensores(numeroSensores);      
    posin = posicao(numeroSensores); 

    /*-------------------- Correção e Movimento ----------------------------*/
    pid = PID(kp, ki, kd, posin, setpoint); 
    mover_motor(pid, correcaoPD, correcaoPE, retaAumentoP); 
}