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

#define TS_COONTROLE   0.5f // Periodo de amostragem do controlador em segundos (2 Hz = 0,5 s)
#define PID_SAIDA_MIN   0.0f // Limite minimo da saida de controle (0% de potencia na lampada)
#define PID_SAIDA_MAX   100.0f // Limite maximo da saida de controle (100% de potencia na lampada)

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

char buffer[20];
uint8_t indice = 0;

float temperatura_MIN = 20.0;
float temperatura_MAX = 60.0;
float temperatura_desejada = 30.0;
float temperatura_convertida = 0.0;
float saida_controle = 0.0f;
PID_Controle pid_temp; //instancia global do controlador PID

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

void atualizar_limites(void){

    char dado;
	char texto[20]; // buffer usado pelo dtostrf() em SET=, KP=, KI= e KD=
    float min_temporario;
    float max_temporario;
	float setpoint_temporario;// faltava declarar esta variavel usada no SET=
	float ganho_temporario; // variavel temporaria para validar KP, KI e KD

    //Verifica se chegou algum dado pela UART
    //UCSR0A: Possuí informações sobre o estado da comunicação serial.
    //RXC0: Indica se existe algum dado recebido aguardando leitura, 1 se sim, 0 se não
    if(UCSR0A & (1 << RXC0)){ 
        dado = UDR0; //Lê o caractere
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

            buffer[indice++] = dado;
        }
        else{

            // Descarta os caracteres restantes até receber ENTER
            while(dado != '\n'){

                while(!(UCSR0A & (1 << RXC0)));

                dado = UDR0;
            }

                indice = 0;
                memset(buffer, 0, sizeof(buffer));
                UART_texto("Erro: comando muito grande!\n");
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

void verificar_setpoint_Serial(void){
    
}

int main(void){

    config_BUZZER();
    
    config_BOTOES();
    
    UART_init();

    while(1){ //Manter loop para microcontrolador funcionar repetidamente
        //Verifica se chegou algum dado pela serial
        atualizar_limites();
        //Exemplo de comando para atualizar
        //MIN=20.3
        //MAX=50.4
        //SET=30.0
        verificar_temperatura(); //Verifica se valor da temperatura está dentro dos limites
        verificar_BOTOES();
    }
}
