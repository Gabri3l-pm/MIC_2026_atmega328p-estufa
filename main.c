/*
*main.c
*
*Create: 12/06/2026 4:20:15 PM
* Author: Gabriel Demossi P. Machado, Lucas Cechin Mário
*/

#define F_CPU 16000000
#include <avr/io.h> //Mapeamento dos registradores || No microship studio #include <xc.h>
#include <stdlib.h>
#include <string.h>
#include <avr/interrupt.h>

#define TS_CONTROLE   0.5f // Periodo de amostragem do controlador em segundos (2 Hz = 0,5 s)
#define PID_SAIDA_MIN   0.0f // Limite minimo da saida de controle (0% de potencia na lampada)
#define PID_SAIDA_MAX   100.0f // Limite maximo da saida de controle (100% de potencia na lampada)
#define USAR_PID        0      // 0 = malha ON-OFF com histerese (obrigatorio) | 1 = malha PID completa
#define HISTERESE_C     0.5f   //banda morta (+/- 0,5 °C) para evitar chaveamento rapido no modo ON-OFF
#define FILTRO_M        120    // Comprimento do filtro FIR de Media Movel (120 amostras a ~120 Hz = janela de ~1 s)

// Estrutura que agrupa parametros e estados internos do controlador PID paralelo
typedef struct {                                
    float Kp;                                        
    float Ki;                                      
    float Kd;                                        
    float Ts;	// Periodo de amostragem fixo em segundos
    float tau_d;	// Constante de tempo do filtro derivativo em s (0.0 = sem filtro extra)
    float u_min;	// Limite inferior de saturacao da saida
    float u_max;    // Limite superior de saturacao da saida
    float integrador;	// Estado interno que acumula a parcela integral ja multiplicada por Ki
    float erro_anterior;	// Armazena e[k-1] para integracao trapezoidal (Tustin)
    float y_anterior;	// Armazena y[k-1] para derivada sobre a medicao (evita tranco no setpoint)
    float d_anterior;	// Armazena D[k-1] para o filtro passa-baixas da parcela derivativa
    uint8_t inicializado; 	// Flag (0/1) que evita pico derivativo na primeira execucao do controle
} PID_Controle;

typedef struct {
    uint16_t amostras[FILTRO_M]; // Buffer circular com as ultimas M leituras brutas do ADC
    uint32_t soma;  // Soma acumulada das M amostras no buffer
    uint8_t pos;    // Posicao atual de escrita no buffer circular (0..FILTRO_M-1)
    uint8_t inicializado;   // Flag para preencher o buffer com a 1a leitura (evita iniciar em 0 °C)
} Filtro_MediaMovel;

char buffer[20];
uint8_t indice = 0;

float temperatura_MIN = 20.0;
float temperatura_MAX = 60.0;
float temperatura_desejada = 30.0;
float temperatura_convertida = 0.0;
float saida_controle = 0.0f;
PID_Controle pid_temp; //instancia global do controlador PID
Filtro_MediaMovel filtro_adc; //instancia global do filtro FIR
volatile uint8_t flag_controle = 0; //flag sinalizada pela ISR do Timer1 a cada 0,5 s
volatile uint8_t flag_amostrar_filtro = 0;// flag sinalizada pela ISR do Timer2 a ~120 Hz

void PID_init(PID_Controle *pid, float Kp, float Ki, float Kd, float Ts, float tau_d, float u_min, float u_max) {
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd; 
    pid->Ts = Ts;  
    pid->tau_d = tau_d;	// Carrega a constante de tempo do filtro derivativo
    pid->u_min = u_min;	// Define o piso de saturacao da saida (0%)
    pid->u_max = u_max;	// Define o teto de saturacao da saida (100%)
    pid->integrador = 0.0f;	// Zera o acumulador integral
    pid->erro_anterior = 0.0f;	// Zera o erro anterior e[k-1]
    pid->y_anterior = 0.0f;	// Zera a medicao anterior y[k-1]
    pid->d_anterior = 0.0f;	// Zera a saida derivativa anterior D[k-1]
	pid->inicializado = 0;	// Marca que a 1a amostra ainda nao foi lida
}

float PID_calcular(PID_Controle *pid, float setpoint, float medicao) {
    float erro = setpoint - medicao;	// Calcula o erro atual e[k] = r[k] - y[k]

    if (!pid->inicializado) {// Verifica se e a primeira execucao apos ligar/resetar
        pid->y_anterior = medicao;// Iguala y[k-1] a medicao atual para evitar degrau falso na derivada
        pid->erro_anterior = 0.0f; // Mantem e[k-1] zerado na partida
        pid->inicializado = 1; // Marca o controlador como inicializado
    }

    float P = pid->Kp * erro; // Calcula a acao proporcional P[k] = Kp * e[k]

    float delta_I = pid->Ki * (pid->Ts * 0.5f) * (erro + pid->erro_anterior); // Calcula o incremento da area do erro
    float I_candidato = pid->integrador + delta_I;// Calcula o valor candidato do integrador antes do anti-windup

    float D = 0.0f;// Inicia a parcela derivativa zerada (garante PI puro se Kd == 0)
    if (pid->Kd > 0.0f) {// So calcula a derivada se o ganho Kd for maior que zero
        float denom = pid->tau_d + pid->Ts;// Denominador comum (tau_d + Ts), sempre maior que zero pois Ts > 0
        D = ((pid->tau_d * pid->d_anterior) - (pid->Kd * (medicao - pid->y_anterior))) / denom; // Derivada filtrada em -y[k]
    }

    //Anti-Windup por Clamping
    float u_candidato = P + I_candidato + D;// Avalia quanto seria a saida sem saturacao
    uint8_t saturando_acima  = (u_candidato > pid->u_max) && (delta_I > 0.0f); // Verdadeiro se saturou em 100% e integrador quer subir mais
    uint8_t saturando_abaixo = (u_candidato < pid->u_min) && (delta_I < 0.0f); // Verdadeiro se saturou em 0% e integrador quer descer mais

    if (!saturando_acima && !saturando_abaixo) {// So atualiza o integrador se ele nao estiver agravando a saturacao
        pid->integrador = I_candidato;// Aceita o novo valor acumulado do integrador
    }                                                 

    float u = P + pid->integrador + D; // Soma final das tres parcelas com o integrador protegido
    if (u > pid->u_max) { // Verifica se ultrapassou o limite superior
        u = pid->u_max;// Trava a saida no teto 
    } else if (u < pid->u_min) {// Verifica se ficou abaixo do limite inferior (0%)
        u = pid->u_min;// Trava a saida no piso
    }

    pid->erro_anterior = erro;// Salva e[k] para ser usado como e[k-1] na proxima iteracao
    pid->y_anterior = medicao;// Salva y[k] para ser usado como y[k-1] na proxima iteracao
    pid->d_anterior = D; // Salva D[k] para ser usado como D[k-1] na proxima iteracao

    return u;// Retorna a potencia de controle
}


float controle_ON_OFF(float setpoint, float medicao) { // Malha simples ON-OFF com histerese
    if (medicao < (setpoint - HISTERESE_C)) { // temperatura abaixo do limite inferior da banda
        return PID_SAIDA_MAX; //liga a lampada em 100%
    } else if (medicao > (setpoint + HISTERESE_C)) { //temperatura acima do limite superior da banda
        return PID_SAIDA_MIN; //desliga a lampada (0%)
    } // <<< [ADICIONADO]
    return saida_controle; //dentro da faixa de histerese mantem o estado anterior
}

void filtro_init(Filtro_MediaMovel *f) {
    f->soma = 0;
    f->pos = 0;
    f->inicializado = 0;
}

void filtro_atualizar(Filtro_MediaMovel *f, uint16_t amostra) {
    if (!f->inicializado) { // Na 1a leitura, preenche todo o buffer com a amostra atual (sem transiente saindo de 0 °C)
        for (uint8_t i = 0; i < FILTRO_M; i++) {
            f->amostras[i] = amostra;
        }
        f->soma = (uint32_t)amostra * FILTRO_M;
        f->pos = 0;
        f->inicializado = 1;
        return;
    }

    f->soma -= f->amostras[f->pos]; // Remove a amostra mais antiga (x[n-M])
    f->amostras[f->pos] = amostra;  // Grava a amostra nova (x[n])
    f->soma += amostra;             // Soma a amostra nova no acumulador

    f->pos++;
    if (f->pos >= FILTRO_M) {
        f->pos = 0;
    }
}

float filtro_obter_temperatura(const Filtro_MediaMovel *f) {
    float adc_medio = (float)f->soma / (float)FILTRO_M;
    return (adc_medio * 500.0f) / 1024.0f;
}

// ADC no canal ADC2 (PC2 / A2): clock de 125 kHz (Datasheet Secao 23.4 exige 50 kHz a 200 kHz)
void config_ADC(void) { // fADC = 16.000.000 / 128 = 125 kHz
    ADMUX = (1 << REFS0) | (1 << MUX1); //REFS1:0=01 (AVCC=5V, Tab. 23-3); ADLAR=0 (dir.); MUX3:0=0010 seleciona ADC2/PC2
    DIDR0 = (1 << ADC2D); // desabilita buffer digital no pino PC2 para reduzir ruido/consumo 
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0); // ADEN=1 liga ADC; ADPS2:0=111 prescaler 128

    ADCSRA |= (1 << ADSC); //dispara 1a conversao de inicializacao
    while (ADCSRA & (1 << ADSC)); //aguarda ADSC voltar a 0 indicando fim da conversao
    (void)ADC; //le ADCL/ADCH e descarta a primeira amostra de estabilizacao
}

uint16_t ler_ADC_bruto(void) {
    ADCSRA |= (1 << ADSC);        // inicia conversao unica no canal ADC2
    while (ADCSRA & (1 << ADSC)); // aguarda 13 ciclos do ADC
    return ADC;                   // retorna contagem bruta 0..1023
}

// Conversao LM35 pelo datasheet (10 mV/°C) com VREF = 5,0 V e ADC de 10 bits (1024 niveis):
// T(°C) = (ADC * 5,0 V) / (1024 * 0,01 V/°C) = ADC * (500,0 / 1024,0)
float ler_temperatura_LM35(void) { 
    ADCSRA |= (1 << ADSC); //inicia conversao unica no canal ADC2
    while (ADCSRA & (1 << ADSC)); //aguarda 13 ciclos do ADC
    uint16_t leitura = ADC; //le ADCL primeiro e ADCH depois
    return ((float)leitura * 500.0f) / 1024.0f; //converte contagem 0..1023 diretamente para graus Celsius
}

// Timer0 em Fast PWM 8 bits (Modo 3, TOP = 0xFF) no pino OC0A (PD6 / pino 6 do Arduino Uno)
// Prescaler 64: fPWM = 16.000.000 / (64 * 256) = 976,56 Hz
void config_PWM(void) { 
    DDRD |= (1 << DDD6); //Configura PD6 (OC0A) como saida digital
    PORTD &= ~(1 << PORTD6); //Inicia pino PD6 em nivel baixo (0V, lampada desligada)
    TCCR0A = (1 << WGM01) | (1 << WGM00); // WGM02:0=011 seleciona Fast PWM 8 bits; COM0A1:0=00 inicia desligado em 0V
    TCCR0B = (1 << CS01) | (1 << CS00); //CS02:0=011 define prescaler 64 para fPWM = 976,56 Hz
    OCR0A = 0; //zera o registrador de comparacao do PWM
} 

void atualizar_PWM(float potencia_percent) {// Aplica potencia de 0,0% a 100,0% no PWM da lampada (trata 0% real sem pulso residual do Fast PWM
    if (potencia_percent <= 0.0f) { //Sse 0%, desconecta OC0A para evitar pulso de 1/256 proprio do Fast PWM
        TCCR0A &= ~(1 << COM0A1); //COM0A1:0=00 devolve controle do pino PD6 para PORTD (Secao 14.9.1)
        PORTD &= ~(1 << PORTD6); //Garante 0V fixo na saida da lampada
        OCR0A = 0;
        return;
    } 

    if (potencia_percent > 100.0f) {//limita teto em 100%
        potencia_percent = 100.0f; //satura em 100%
    }

    OCR0A = (uint8_t)((potencia_percent * 255.0f) / 100.0f + 0.5f); //converte 0..100% para 0..255 com arredondamento
    TCCR0A |= (1 << COM0A1); //COM0A1:0=10 ativa Fast PWM nao-inversor no pino OC0A/PD6
} 
// Timer1 (16 bits) em Modo CTC (Modo 4, TOP = OCR1A) para base de tempo exata de 0,5 s (2 Hz) 
// Prescaler 256: OCR1A = [(16.000.000 * 0,5) / 256] - 1 = 31249 (erro = 0,000%)
void config_Timer1_2Hz(void) {
    TCCR1A = 0x00; //desconecta pinos OC1A/OC1B e define WGM11:0=00
    TCCR1B = (1 << WGM12) | (1 << CS12); //WGM13:0=0100 ativa modo CTC (Tab. 15-5); CS12:0=100 prescaler 256
    OCR1A = 31249; // conta de 0 a 31249 (31250 pulsos * 16 us = 0,500000 s exatos)
    TIMSK1 = (1 << OCIE1A); //habilita interrupcao de Compare Match A no Timer1 
} 

 
ISR(TIMER1_COMPA_vect) { // Rotina de interrupcao do Timer1 Compare Match A, frequencia de 2 hz
    flag_controle = 1; //avisa o main() para ler o LM35, atualizar o controle e enviar pela UART
}

// Timer2 (8 bits) em Modo CTC (Modo 2, TOP = OCR2A) para amostragem do filtro em ~120 Hz
// Prescaler 1024: OCR2A = [(16.000.000 / (1024 * 120)) - 1] = 129 -> f = 120,19 Hz
void config_Timer2_120Hz(void) {
    TCCR2A = (1 << WGM21);                            // WGM22:0=010 ativa modo CTC; pinos OC2A/OC2B desconectados
    TCCR2B = (1 << CS22) | (1 << CS21) | (1 << CS20); // CS22:0=111 define prescaler 1024 no Timer2
    OCR2A = 129;                                      // conta de 0 a 129 (130 pulsos * 64 us = 8,32 ms -> ~120,19 Hz)
    TIMSK2 = (1 << OCIE2A);                           // habilita interrupcao de Compare Match A no Timer2
}

ISR(TIMER2_COMPA_vect) { // Rotina de interrupcao do Timer2 Compare Match A, frequencia de ~120 Hz
    flag_amostrar_filtro = 1; // avisa o main() para amostrar o ADC e alimentar o filtro FIR
}

void config_BUZZER(void){
    DDRB |= (1 << PB0); //Configura PB0 como saída
    PORTB &= ~(1 << PB0); // Coloca PB0 em nível lógico LOW (0)
    //PB0 é o pino 8 do arduíno, para chegar ao buzzer da bancada PIC-2377, é necessário realizar a conexão no pino CH1-6
}

void config_BOTOES(void){
    // Configura PC0 e PC1 como entradas
    DDRC &= ~((1 << PC0) | (1 << PC1));

    // Habilita os resistores internos de pull-up
    PORTC |= (1 << PC0) | (1 << PC1);
}

void UART_init(void){
    //Baud rate 9600
    UBRR0H = 0;
    UBRR0L = 103;
    
    //Habilita transmissão e recepção
    UCSR0B = (1 << RXEN0) | (1 << TXEN0);
    
    //Configuração 8 bits, 1 stop bit
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}

void verificar_temperatura(void){
    if((temperatura_convertida < temperatura_MIN) || (temperatura_convertida > temperatura_MAX)){
        PORTB |= (1 << PB0); // Liga o Buzzer caso esteja fora dos limites
    }
    else{
        PORTB &= ~(1 << PB0);
    }
}

void UART_transmitir(char dado){ //Função para encaminhar caracteres pela comunicação serial ex: UART_transmitir('A');

    while(!(UCSR0A & (1 << UDRE0))); //Verifica se o registrador de transmissão da UART está disponível para receber um novo dado e quando disponível da sequência no código

    UDR0 = dado; //Adiciona o caractere no registrador de transmissão
}

void UART_texto(const char *texto){ //Função para encaminhar uma frase pela comunicação serial ex: UART_texto('Temperatura fora dos limites') && adicionado const para evitar avisos ao passar texto entre aspas

    while(*texto){ //Transmite letra por letra da frase através da função UART_transmitir();

        UART_transmitir(*texto);

        texto++; //Avança 1 caractere
    }
}

void enviar_telemetria_UART(void) { // Envia periodicamente temperatura atual, setpoint e potencia PWM pela UART
    char texto[12]; // buffer temporario para formatar floats com dtostrf()

    UART_texto("Temp: ");
    dtostrf(temperatura_convertida, 5, 1, texto); //formata temperatura em °C com 1 casa decimal
    UART_texto(texto);
    UART_texto(" C | Set: ");
    dtostrf(temperatura_desejada, 5, 1, texto); // Formata setpoint atual em °C
    UART_texto(texto); 
    UART_texto(" C | PWM: "); 
    dtostrf(saida_controle, 5, 1, texto); //formata duty cycle atual em %
    UART_texto(texto);
    UART_texto("%\r\n"); //Encerra a linha de telemetria
} 

void atualizar_limites(void){

    char dado; // Armazena temporariamente cada caractere recebido pela UART.
	char texto[20]; //Buffer utilizado para converter valores numéricos em texto através da função dtostrf()
    float min_temporario; //Armazena temporariamente o novo limite mínimo
    float max_temporario; //Armazena temporariamente o novo limite máximo
	float setpoint_temporario; //Armazena temporariamente o novo setpoint.
	float ganho_temporario; //Armazena temporariamente os novos ganhos do PID (KP, KI e KD).

    //Verifica se chegou algum dado pela UART
    //UCSR0A: Possuí informações sobre o estado da comunicação serial.
    //RXC0: Indica se existe algum dado recebido aguardando leitura, 1 se sim, 0 se não
    if(UCSR0A & (1 << RXC0)){ 
        dado = UDR0; // Lê o caractere recebido e armazena na variável 'dado' e retira do registrador de recepção
        if(dado == '\r'){//Correção para terminais que encaminham \r\n em caso de enter
            return;
        }
        else if(dado == '\n'){ //Se enter/quebra de linha, acabou o comando

            buffer[indice] = '\0'; //Indica o final da string

            if(strncmp(buffer, "MIN=", 4) == 0){//Compara duas Strings, no caso Buffer e "MIN=", se MIN= estiver nos 4 primeiros caracteres de buffer, sabemos que o usuário quer alterar o valor mínimo, se iguais retornam 0(entrando no if)

                min_temporario = atof(&buffer[4]);//Extrai do buffer somente o valor digitado
                if((min_temporario < 0) || (min_temporario >= temperatura_MAX)){
                  UART_texto("Valor min inválido\n");
                }
                else{
                    temperatura_MIN = min_temporario;
                    UART_texto("MIN atualizado!\r\n");//Imprime no serial a mensagem avisando que a temperatura foi atualizada
                    if(temperatura_desejada <= temperatura_MIN){
                        temperatura_desejada = (temperatura_MIN + ((temperatura_MAX - temperatura_MIN)/2));
                        UART_texto("setpoint atualizado!\n");
                    }
                }
            }

            else if(strncmp(buffer, "MAX=", 4) == 0){//Compara duas Strings, no caso Buffer e "MAX=", se MAX= estiver nos 4 primeiros caracteres de buffer, sabemos que o usuário quer alterar o valor máximo, se iguais retornam 0(entrando no if)

                max_temporario = atof(&buffer[4]);//Extrai do buffer somente o valor digitado
                if(max_temporario <= temperatura_MIN){
                    UART_texto("Valor max inválido\n");
                }
                else{
                    temperatura_MAX = max_temporario;
                    UART_texto("MAX atualizado!\r\n");//Imprime no serial a mensagem avisando que a temperatura foi atualizada
                    if(temperatura_desejada >= temperatura_MAX){
                        temperatura_desejada = (temperatura_MIN + ((temperatura_MAX - temperatura_MIN)/2));
                        UART_texto("setpoint atualizado!\n");
                    }
                }
            }
            
            else if(strncmp(buffer, "SET=", 4) == 0){//Compara duas Strings, no caso Buffer e "SET=", se SET= estiver nos 4 primeiros caracteres de buffer, sabemos que o usuário quer alterar o valor máximo, se iguais retornam 0(entrando no if)

                setpoint_temporario = atof(&buffer[4]);//Extrai do buffer somente o valor digitado
                if((setpoint_temporario < temperatura_MIN) || (setpoint_temporario > temperatura_MAX)){
                    UART_texto("Valor setpoint inválido\n");
                }
                else{
                    temperatura_desejada = setpoint_temporario;
                    UART_texto("Setpoint atualizado para: ");
                    dtostrf(temperatura_desejada, 5, 1, texto); //dtostrf(valor, largura, casas_decimais, destino);
                    UART_texto(texto);
                    UART_texto("\r\n");
                }
            }

			else if(strncmp(buffer, "KP=", 3) == 0){ //comando serial para ajustar Kp (ex: KP=2.5)
                ganho_temporario = atof(&buffer[3]); //extrai numero apos "KP="
                if(ganho_temporario < 0.0f){ // impede ganho negativo
                    UART_texto("Valor KP invalido\r\n"); 
                }
                else{ 
                    pid_temp.Kp = ganho_temporario; // <<<atualiza Kp na struct do PID
                    UART_texto("KP atualizado para: "); 
                    dtostrf(pid_temp.Kp, 6, 3, texto);//3 casas decimais para ganhos pequenos
                    UART_texto(texto);
                    UART_texto("\r\n");
                } 
            } 

            else if(strncmp(buffer, "KI=", 3) == 0){ // comando serial para ajustar Ki (ex: KI=0.08)
                ganho_temporario = atof(&buffer[3]); // extrai numero apos "KI="
                if(ganho_temporario < 0.0f){ // impede ganho negativo
                    UART_texto("Valor KI invalido\r\n"); 
                } 
                else{
                    pid_temp.Ki = ganho_temporario;//atualiza Ki na struct do PID
                    if(ganho_temporario == 0.0f){ //se zerar Ki, limpa o integrador acumulado
                        pid_temp.integrador = 0.0f;
                    } 
                    UART_texto("KI atualizado para: "); 
                    dtostrf(pid_temp.Ki, 6, 3, texto); 
                    UART_texto(texto); 
                    UART_texto("\r\n");
                } 
            } 

            else if(strncmp(buffer, "KD=", 3) == 0){ // comando serial para ajustar Kd (0.0 = PI puro)
                ganho_temporario = atof(&buffer[3]); // extrai numero apos "KD="
                if(ganho_temporario < 0.0f){ // impede ganho negativo
                    UART_texto("Valor KD invalido\r\n"); 
                } 
                else{
                    pid_temp.Kd = ganho_temporario; // atualiza Kd na struct do PID
                    if(ganho_temporario == 0.0f){ // se zerar Kd, limpa memoria da derivada
                        pid_temp.d_anterior = 0.0f;
                    } 
                    UART_texto("KD atualizado para: ");
                    dtostrf(pid_temp.Kd, 6, 3, texto); 
                    UART_texto(texto); 
                    UART_texto("\r\n");
                } 
            } 
            else{
                UART_texto("Comando invalido!\r\n");//Avisa que o comando foi inválido
            }

            indice = 0; //retorna o indice para 0
        }

        else if(indice < sizeof(buffer) - 1){

            buffer[indice++] = dado; // Armazena o caractere recebido na posição atual e incrementa o índice para a próxima posição.
        }
        else{

            // Descarta os caracteres restantes até receber ENTER
            while(dado != '\n'){

                while(!(UCSR0A & (1 << RXC0)));

                dado = UDR0;
            }

                indice = 0; //Reinicia o índice para permitir receber um novo comando.
                memset(buffer, 0, sizeof(buffer));  //Limpa todo o conteúdo anterior do buffer.
                UART_texto("Erro: comando muito grande!\n"); //Informa que o comando ultrapassou o tamanho permitido.
        }
        
    }
}

void verificar_BOTOES(void){
    char texto[20];
    
    // Verifica se PC0 foi pressionado para aumentar o setpoint
    if(!(PINC & (1 << PC0))){

        if((temperatura_desejada + 0.1) <= temperatura_MAX){
            temperatura_desejada += 0.1;
            UART_texto("Setpoint atualizado para: ");
            dtostrf(temperatura_desejada, 5, 1, texto);
            UART_texto(texto);
            UART_texto("\r\n");
        }

        // Aguarda o botão ser solto
        while(!(PINC & (1 << PC0)));
    }

    // Verifica se PC1 foi pressionado para diminuir o setpoint
    if(!(PINC & (1 << PC1))){

        if((temperatura_desejada - 0.1) >= temperatura_MIN){
            temperatura_desejada -= 0.1;
            UART_texto("Setpoint atualizado para: ");
            dtostrf(temperatura_desejada, 5, 1, texto); //dtostrf(valor, largura, casas_decimais, destino);
            UART_texto(texto);
            UART_texto("\r\n");
        }

        // Aguarda o botão ser solto
        while(!(PINC & (1 << PC1)));
    }
}

int main(void){
	uint8_t contador_envio = 0; //Divide a taxa de 0,5 s por 2 para enviar telemetria a cada 1,0 s

    config_BUZZER();
    
    config_BOTOES();
    
    UART_init();

	config_ADC();

    filtro_init(&filtro_adc);

    filtro_atualizar(&filtro_adc, ler_ADC_bruto()); // Pre-carrega o buffer com a temperatura ambiente inicial

	config_PWM();

    config_Timer1_2Hz();

    config_Timer2_120Hz();

	PID_init(&pid_temp, 2.0f, 0.1f, 0.0f, TS_CONTROLE, 0.5f, PID_SAIDA_MIN, PID_SAIDA_MAX);

	sei();

    while(1){ //Manter loop para microcontrolador funcionar repetidamente
        //Verifica se chegou algum dado pela serial
        atualizar_limites();
        //Exemplo de comando para atualizar
        //MIN=20.3
        //MAX=50.4
        //SET=30.0
        verificar_temperatura(); //Verifica se valor da temperatura está dentro dos limites
        verificar_BOTOES();

        if(flag_amostrar_filtro){ // Coleta 1 amostra do ADC a ~120 Hz para o filtro FIR de media movel
            flag_amostrar_filtro = 0;
            filtro_atualizar(&filtro_adc, ler_ADC_bruto());
        }

		if(flag_controle){ //executa a malha exatamente a cada 0,5 s (2 Hz) sem usar _delay_ms()
            flag_controle = 0; //limpa a flag para o proximo disparo do Timer1

            temperatura_convertida = ler_temperatura_LM35(); //le ADC2 e converte tensao do LM35 para °C
            verificar_temperatura(); //movido para dentro da cadencia de 0,5 s apos atualizar a leitura

            if(USAR_PID){ //seleciona o algoritmo de controle conforme a macro do topo
                saida_controle = PID_calcular(&pid_temp, temperatura_desejada, temperatura_convertida); //malha PID paralela
            } else {
                saida_controle = controle_ON_OFF(temperatura_desejada, temperatura_convertida); // Controle ON-OFF com histerese
            }

            atualizar_PWM(saida_controle); //atualiza o duty cycle (0% a 100%) no pino PD6 da lampada

            contador_envio++; //conta ticks de 0,5 s
            if(contador_envio >= 2){ //2 * 0,5 s = 1,0 s
                contador_envio = 0; //reinicia divisor de telemetria
                enviar_telemetria_UART(); // envia Temp, Set e PWM pela serial a cada 1 segundo
            } 
        } 
    }
}
