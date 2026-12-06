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

char buffer[20];
uint8_t indice = 0;

float temperatura_MIN = 20.0;
float temperatura_MAX = 60.0;

float temperatura_convertida = 0.0;

void config_BUZZER(void){
    DDRB |= (1 << PB0); //Configura PB0 como saída
    PORTB &= ~(1 << PB0); // Coloca PB0 em nível lógico LOW (0)
    //PB0 é o pino 8 do arduíno, para chegar ao buzzer da bancada PIC-2377, é necessário realizar a conexão no pino CH1-6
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

void UART_texto(char *texto){ //Função para encaminhar uma frase pela comunicação serial ex: UART_texto('Temperatura fora dos limites')

    while(*texto){ //Transmite letra por letra da frase através da função UART_transmitir();

        UART_transmitir(*texto);

        texto++; //Avança 1 caractere
    }
}

void atualizar_limites(void){

    char dado;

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

                temperatura_MIN = atof(&buffer[4]);//Extrai do buffer somente o valor digitado

                UART_texto("MIN atualizado!\r\n");//Imprime no serial a mensagem avisando que a temperatura foi atualizada
            }

            else if(strncmp(buffer, "MAX=", 4) == 0){//Compara duas Strings, no caso Buffer e "MAX=", se MAX= estiver nos 4 primeiros caracteres de buffer, sabemos que o usuário quer alterar o valor máximo, se iguais retornam 0(entrando no if)

                temperatura_MAX = atof(&buffer[4]);//Extrai do buffer somente o valor digitado

                UART_texto("MAX atualizado!\r\n");//Imprime no serial a mensagem avisando que a temperatura foi atualizada
            }

            else{

                UART_texto("Comando invalido!\r\n");//Avisa que o comando foi inválido
            }

            indice = 0; //retorna o indice para 0
        }

        else if(indice < sizeof(buffer) - 1){

            buffer[indice++] = dado;//Adiciona o caractere digitado no buffer
        }
    }
}

int main(void){

    config_BUZZER();
    
    UART_init();

    while(1){ //Manter loop para microcontrolador funcionar repetidamente
        //Verifica se chegou algum dado pela serial
        atualizar_limites();
        //Exemplo de comando para atualizar
        //MIN=20
        //MAX=50
        verificar_temperatura(); //Verifica se valor da temperatura está dentro dos limites
    }
}
