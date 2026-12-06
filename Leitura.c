#define F_CPU 16000000UL
#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdio.h>

volatile uint8_t flag_amostrar = 0;
volatile uint8_t coletando = 0;
uint32_t tempo_ms = 0;

// Inicialização da UART (9600 bps, 8N1)
void UART_init(void) {
    uint16_t ubrr = 103; // (16000000/(16 * 9600)) - 1 = 103
    UBRR0H = (uint8_t)(ubrr >> 8);
    UBRR0L = (uint8_t)ubrr;
    UCSR0B = (1 << TXEN0) | (1 << RXEN0);   // Habilita TX (PD1) e RX (PD0)
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00); // 8 bits de dados, 1 stop bit
}

void UART_tx(char c) {
    while (!(UCSR0A & (1 << UDRE0)));
    UDR0 = c;
}

void UART_str(const char *s) {
    while (*s) {
        UART_tx(*s++);
    }
}

//Inicialização do ADC (Referência AVCC = 5V, Prescaler 128)
void ADC_init(void) {
    // REFS0 = 1 (AVCC como referência), MUX[3:0] = 0000 (Canal ADC0 / pino PC0)
    ADMUX = (1 << REFS0);
    // Habilita ADC e define clock do ADC = 16MHz / 128 = 125kHz
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
}

uint16_t ADC_read(uint8_t canal) {
    ADMUX = (ADMUX & 0xF0) | (canal & 0x0F); // Seleciona o canal (0 a 5)
    ADCSRA |= (1 << ADSC);                   // Inicia a conversão
    while (ADCSRA & (1 << ADSC));            // Aguarda conversão terminar
    return ADC;                              // Retorna valor de 0 a 1023
}

// Timer1 em modo CTC para amostragem fixa a cada 0,5s (500ms)
void Timer1_init(void) {
    TCCR1A = 0x00;
    TCCR1B = (1 << WGM12) | (1 << CS12) | (1 << CS10); // Modo CTC, Prescaler 1024
    // OCR1A = [(16.000.000 * 0,5) / 1024] - 1 = 7811
    OCR1A = 7811;
    TIMSK1 = (1 << OCIE1A); // Habilita interrupção por comparação A
}

ISR(TIMER1_COMPA_vect) {
    if (coletando) {
        flag_amostrar = 1;
    }
}

int main(void) {
    char buffer[40];
    uint16_t leitura_adc;
    uint32_t temp_x100;

    UART_init();
    ADC_init();
    Timer1_init();
    sei(); // Habilita interrupções globais

    UART_str("Pronto. Envie 'i' para iniciar a coleta ou 'p' para parar.\r\n");

    while (1) {
        // Verifica se chegou algum comando pela serial
        if (UCSR0A & (1 << RXC0)) {
            char cmd = UDR0;
            if (cmd == 'i' || cmd == 'I') {
                tempo_ms = 0;
                coletando = 1;
                UART_str("Tempo_s;ADC;Temperatura_C\r\n");
            } else if (cmd == 'p' || cmd == 'P') {
                coletando = 0;
                UART_str("Coleta finalizada.\r\n");
            }
        }

        // Executa a leitura e envio no instante exato definido pelo Timer1
        if (flag_amostrar) {
            flag_amostrar = 0;

            leitura_adc = ADC_read(0); // Lê o pino PC0 (A0)
            
            // Converte para °C com 2 casas decimais: (ADC * 50000) / 1024
            temp_x100 = ((uint32_t)leitura_adc * 50000UL) / 1024UL;

            uint16_t seg_int = tempo_ms / 1000;
            uint16_t seg_dec = (tempo_ms % 1000) / 100;
            uint16_t temp_int = temp_x100 / 100;
            uint16_t temp_dec = temp_x100 % 100;

            sprintf(buffer, "%u.%u;%u;%u.%02u\r\n", seg_int, seg_dec, leitura_adc, temp_int, temp_dec);
            UART_str(buffer);

            tempo_ms += 500; // Incrementa 0,5s, Taxa de amostragem 
        }
    }
}