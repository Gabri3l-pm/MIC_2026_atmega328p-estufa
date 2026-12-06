//Ajeitando codigo para possivel projetos de filtro
//Codigo ajeitado para ter uma frequencia de amostragem de 4000hz
//Com o intuito de ver se ha ruido de 60 Hz, e diminuir o maximo de Aliasing

#define F_CPU 16000000UL                          
#include <avr/io.h>                                  
#include <avr/interrupt.h>                           
#include <stdint.h>  // Define tipos inteiros de tamanho fixo (uint8_t, uint16_t, uint32_t)

#define TEMPO_COLETA_SEGUNDOS 60UL // Tempo total de coleta em segundos
#define FS_AMOSTRAGEM_HZ 4000UL  // Frequencia de amostragem do Timer1 em Hz 
// Total de amostras = 60 s * 4000 amostras/s = 240.000 amostras
#define TOTAL_AMOSTRAS        (TEMPO_COLETA_SEGUNDOS * FS_AMOSTRAGEM_HZ)


volatile uint8_t flag_amostrar = 0;// Flag avisando o main() que o Timer1 disparou
volatile uint8_t coletando = 0;// Flag indicando se a coleta esta ativa (1) ou parada (0)

// UART em 500.000 bps (Modo Assincrono Normal, U2X0 = 0, erro = 0,0%)
// UBRR0 = (fOSC / (16 * BAUD)) - 1 = (16.000.000 / (16 * 500.000)) - 1 = 1
void UART_init(void) {                               
    UCSR0A = 0x00;// Zera UCSR0A: seleciona modo normal (U2X0=0) e desativa multiprocessador 
    UBRR0H = 0;// Carrega 0 nos 4 bits mais significativos do divisor de baud rate 
    UBRR0L = 1;// Carrega 1 nos 8 bits baixos; escrever em UBRR0L atualiza o gerador de baud rate 
    UCSR0B = (1 << TXEN0) | (1 << RXEN0);// Habilita transmissor TXD/PD1 (TXEN0=1) e receptor RXD/PD0 (RXEN0=1), sem interrupcoes 
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);// Configura quadro 8N1: assincrono (UMSEL01:0=00), sem paridade, 1 stop bit, 8 bits 
}                                                   

static inline void UART_tx(char c) {// Envia 1 caractere pela serial (inline elimina o custo de chamada de funcao)
    while (!(UCSR0A & (1 << UDRE0)));// Aguarda o bit UDRE0 (bit 5 de UCSR0A) ir a 1, indicando buffer de envio vazio 
    UDR0 = c;// Escreve o byte no registrador de dados UDR0, iniciando o envio pelo pino TX 
}                                                     

void UART_str(const char *s) {// Envia uma cadeia de caracteres (string) terminada em nulo '\0'
    while (*s) {// Repete enquanto o caractere atual apontado por 's' for diferente de zero
        UART_tx(*s++);// Envia o caractere atual e avanca o ponteiro para o proximo byte
    }                                               
}                                                    

// Converte inteiro de 0 a 1023 para texto ASCII
void UART_tx_u16(uint16_t val) {// Inicia a funcao de envio rapido do valor lido no ADC (0..1023)
    uint8_t digito; // Variavel temporaria de 8 bits para contar cada algarismo decimal
    uint8_t iniciou = 0;// Flag para suprimir zeros a esquerda

    if (val >= 1000) {// Contagem de milhares
        UART_tx('1');
        val -= 1000;
        iniciou = 1;
    } 

    digito = 0;// Zera o contador da casa das centenas
                                         
    while (val >= 100) {// Contador de centenas
        val -= 100;                                  
        digito++;                                   
    }                                                 
    if (digito || iniciou) { // Envia o digito se ele for diferente de zero ou se ja houve milhar
        UART_tx('0' + digito);                     
        iniciou = 1;                                 
    }                                                

    digito = 0;// Zera o contador da casa das dezenas
    while (val >= 10) {  // Contador de dezenas
        val -= 10;                                 
        digito++;                                  
    }                                                
    if (digito || iniciou) {                        
        UART_tx('0' + digito);
    }                                               

    UART_tx('0' + (uint8_t)val);// EConta as unidade
    UART_tx('\n');                                   
}                                                    

// ADC com maxima precisao (10 bits): exige clock entre 50 kHz e 200 kHz
// Com prescaler 128: fADC = 16.000.000 / 128 = 125 kHz (conversao normal = 13 ciclos = 104 us)
void ADC_init(void) { 
    ADMUX = (1 << REFS0); // Usa AVCC (5V) como referencia; ADLAR=0 (dir.); MUX3:0=0000 seleciona ADC0/PC0 
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0); // ADEN=1 liga o ADC; ADPS2:0=111 define prescaler 128 

    ADCSRA |= (1 << ADSC);// Dispara a 1a conversao leva 25 ciclos de clock do ADC para inicializar o circuito analogico)
    while (ADCSRA & (1 << ADSC));// Aguarda ADSC voltar a 0,
    (void)ADC; // Le e descarta a 1a amostra para liberar os registradores ADCL e ADCH
}                                                     

static inline uint16_t ADC_read_ch0(void) {// Realiza uma leitura de 10 bits no canal ADC0 (pino PC0) ja selecionado em ADMUX
    ADCSRA |= (1 << ADSC); // Seta o bit ADSC em ADCSRA para iniciar conversao unica 
    while (ADCSRA & (1 << ADSC));   // Aguarda hardware zerar ADSC ao concluir os 13 ciclos 
    return ADC; // Le ADCL primeiro e ADCH depois 
}                                                    

// Timer1 em Modo CTC (Modo 4, TOP = OCR1A) para amostragem fixa de 4000 Hz (Ts = 250 us)
//OCR1A = [(fOSC * Ts) / Prescaler] - 1 = [(16.000.000 * 0,00025) / 8] - 1 = 499
void Timer1_init_4kHz(void) {// Inicia a configuracao da base de tempo no Timer/Counter1 (16 bits)
    TCCR1A = 0x00;// Desconecta pinos OC1A/OC1B (COM1A/B=00) e define WGM11:0=00
    TCCR1B = (1 << WGM12) | (1 << CS11);// WGM13:0=0100 ativa modo CTC com TOP=OCR1A CS12:0=010 seleciona prescaler 8 
    OCR1A  = 499; // Define TOP=499: conta de 0 a 499 (500 pulsos * 0,5 us = 250 us exatos) (pag. 111)
    TIMSK1 = (1 << OCIE1A);// Seta OCIE1A (bit 1) para gerar interrupcao sempre que TCNT1 igualar OCR1A
}

// Rotina de Interrupcao do Timer1 Compare Match A
// O hardware limpa automaticamente o flag OCF1A
ISR(TIMER1_COMPA_vect) {// Executa a cada 250 us exatos (4000 Hz)
    if (coletando) {// Verifica se o usuario ja deu o comando de partida pela serial
        flag_amostrar = 1;// Sinaliza para o main() realizar a leitura do ADC e o envio serial
    }                                                
}                                                     

int main(void) {// Funcao principal executada apos o reset do microcontrolador
    uint32_t amostras_enviadas = 0; // Contador de 32 bits para controlar o tempo exato de coleta

    DDRB |= (1 << DDB5);// Configura pino PB5 como saida 
    PORTB &= ~(1 << PORTB5);// Coloca PB5 em nivel logico baixo

    UART_init();// Inicializa a comunicacao serial USART0 em 500.000 bps (8N1)
    ADC_init(); // Inicializa o ADC em 125 kHz (10 bits) e faz a conversao de descarte
    Timer1_init_4kHz();// Configura o Timer1 em modo CTC para disparar a cada 250 us (4000 Hz)
    sei();  //Interrupcao global

    UART_str("PRONTO\n");// Avisa ao terminal do PC que o ATmega328P terminou de inicializar

    while (1) { // Laco principal de espera e execucao da coleta
        if (UCSR0A & (1 << RXC0)) {// Testa bit RXC0 (bit 7 de UCSR0A): vale 1 quando ha byte nao lido na serial
            char cmd = UDR0; // Le o caractere recebido em UDR0 (ler UDR0 limpa automaticamente a flag RXC0)

            if ((cmd == 'i' || cmd == 'I') && !coletando) {
                PORTB |= (1 << PORTB5);// Coloca PB5 em nivel alto
                amostras_enviadas = 0;// Zera o contador de amostras enviadas
                TCNT1 = 0; // Zera o contador de 16 bits do Timer1
                TIFR1 = (1 << OCF1A); // Limpa flag OCF1A pendente
                flag_amostrar = 0;// Garante que nenhuma flag antiga de amostra esteja pendente
                coletando = 1;// Libera a ISR do Timer1 para comecar a disparar as amostras
            } else if ((cmd == 'p' || cmd == 'P') && coletando) { // Permite parar manualmente antes do tempo caso o PC envie 'p'
                coletando = 0;// Bloqueia novas amostras na ISR
                break;// encerrar o codigo
            }                                        
        } 

        if (flag_amostrar) {// Verifica se o Timer1 completou
            flag_amostrar = 0;// Limpa a flag imediatamente para detectar o proximo disparo do Timer1

            uint16_t leitura = ADC_read_ch0();  // Le o valor da tensao do sensor LM35 no pino PC0
            UART_tx_u16(leitura);  // Envia a leitura em formato texto pela serial em menos de 105 us
            amostras_enviadas++; // Incrementa o total de amostras ja coletadas e transmitidas

            if (amostras_enviadas >= TOTAL_AMOSTRAS) { // Verifica se atingiu exatamente o tempo configurado
                coletando = 0;// Para a geracao de novas amostras na ISR
                break; //encerrar o programa
            }                                        
        }                                             
    }                                              

    TIMSK1 = 0x00;                                    // Desabilita todas as interrupcoes do Timer1 (OCIE1A=0)
    PORTB &= ~(1 << PORTB5);                          // Coloca PB5 em nivel baixo (0V): apaga o LED sinalizando fim do processo 
    UART_str("FIM\n");                                // Envia "FIM" para o script do PowerShell encerrar a gravacao e montar o CSV

    while (1) {                                       // Laco de encerramento: mantem o microcontrolador parado com LED apagado ate novo reset
    }                                                 

    return 0;                                         
}                                              