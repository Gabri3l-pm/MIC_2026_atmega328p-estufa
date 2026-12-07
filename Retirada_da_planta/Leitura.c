//Ajeitando codigo para possivel projetos de filtro
//Codigo ajeitado para ter uma frequencia de amostragem de 120Hz
//Com o intuito de ver se ha ruido de 60 Hz, 2x acima como diz o Teorema de Nyquist

//Codigo adaptado para frequencia de amostragem de 120 Hz (Ts = 8,333 ms)

#define F_CPU 16000000UL
#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdint.h>  // Define tipos inteiros de tamanho fixo (uint8_t, uint16_t, uint32_t)

#define TEMPO_COLETA_SEGUNDOS 300UL  // Tempo total de coleta em segundos (3 minutos)
#define FS_AMOSTRAGEM_HZ      120UL  // Frequencia de amostragem do Timer1 em Hz
// Total de amostras = 180 s * 120 amostras/s = 21.600 amostras
#define TOTAL_AMOSTRAS        (TEMPO_COLETA_SEGUNDOS * FS_AMOSTRAGEM_HZ)

volatile uint8_t flag_amostrar = 0;  // Flag avisando o main() que o Timer1 disparou
volatile uint8_t coletando = 0;      // Flag indicando se a coleta esta ativa (1) ou parada (0)

// UART em 500.000 bps (Modo Assincrono Normal, U2X0 = 0, erro = 0,0%)
// UBRR0 = (fOSC / (16 * BAUD)) - 1 = (16.000.000 / (16 * 500.000)) - 1 = 1
void UART_init(void) {
    UCSR0A = 0x00;                           // Modo normal (U2X0=0) e multiprocessador desativado
    UBRR0H = 0;                              // 4 bits mais significativos do divisor de baud rate
    UBRR0L = 1;                              // 8 bits baixos (500.000 bps)
    UCSR0B = (1 << TXEN0) | (1 << RXEN0);    // Habilita TXD/PD1 e RXD/PD0, sem interrupcoes
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);  // Quadro 8N1: assincrono, sem paridade, 1 stop bit, 8 bits
}

static inline void UART_tx(char c) {
    while (!(UCSR0A & (1 << UDRE0)));        // Aguarda buffer de envio vazio
    UDR0 = c;                                // Envia o byte pelo pino TX
}

void UART_str(const char *s) {
    while (*s) {
        UART_tx(*s++);
    }
}

// Converte inteiro de 0 a 1023 para texto ASCII
void UART_tx_u16(uint16_t val) {
    uint8_t digito;
    uint8_t iniciou = 0;

    if (val >= 1000) {
        UART_tx('1');
        val -= 1000;
        iniciou = 1;
    }

    digito = 0;
    while (val >= 100) {
        val -= 100;
        digito++;
    }
    if (digito || iniciou) {
        UART_tx('0' + digito);
        iniciou = 1;
    }

    digito = 0;
    while (val >= 10) {
        val -= 10;
        digito++;
    }
    if (digito || iniciou) {
        UART_tx('0' + digito);
    }

    UART_tx('0' + (uint8_t)val);
    UART_tx('\n');
}

// ADC com maxima precisao (10 bits): fADC = 16.000.000 / 128 = 125 kHz (13 ciclos = 104 us)
void ADC_init(void) {
    ADMUX = (1 << REFS0);                                               // Referencia AVCC (5V); canal ADC0/PC0
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);  // Liga ADC com prescaler 128

    ADCSRA |= (1 << ADSC);                                              // 1a conversao de inicializacao (25 ciclos)
    while (ADCSRA & (1 << ADSC));
    (void)ADC;                                                          // Descarta a 1a amostra
}

static inline uint16_t ADC_read_ch0(void) {
    ADCSRA |= (1 << ADSC);         // Inicia conversao unica no canal ADC0 (pino PC0)
    while (ADCSRA & (1 << ADSC));  // Aguarda termino (104 us)
    return ADC;                    // Retorna valor de 10 bits (0..1023)
}

// Timer1 em Modo CTC (Modo 4, TOP = OCR1A) para amostragem fixa de 120 Hz (Ts = 8,3335 ms)
// OCR1A = [(fOSC / (Prescaler * Fs)) - 1] = [(16.000.000 / (8 * 120)) - 1] = 16666
void Timer1_init_120Hz(void) {
    TCCR1A = 0x00;                        // Desconecta pinos OC1A/OC1B e define WGM11:0=00
    TCCR1B = (1 << WGM12) | (1 << CS11);  // Modo CTC (TOP=OCR1A) com prescaler 8 (0,5 us por pulso)
    OCR1A  = 16666;                       // Conta de 0 a 16666 (16667 pulsos * 0,5 us = 8,3335 ms -> 119,998 Hz)
    TIMSK1 = (1 << OCIE1A);               // Habilita interrupcao de Compare Match A
}

// Rotina de Interrupcao do Timer1 Compare Match A (executa a cada 8,3335 ms -> ~120 Hz)
ISR(TIMER1_COMPA_vect) {
    if (coletando) {
        flag_amostrar = 1;
    }
}

int main(void) {
    uint32_t amostras_enviadas = 0;

    DDRB |= (1 << DDB5);        // Configura pino PB5 (LED da placa) como saida
    PORTB &= ~(1 << PORTB5);    // Inicia com LED apagado

    UART_init();                // Inicializa USART0 em 500.000 bps (8N1)
    ADC_init();                 // Inicializa ADC em 125 kHz (10 bits)
    Timer1_init_120Hz();        // Configura Timer1 para 120 Hz
    sei();                      // Habilita interrupcoes globais

    UART_str("PRONTO\n");

    while (1) {
        if (UCSR0A & (1 << RXC0)) {
            char cmd = UDR0;

            if ((cmd == 'i' || cmd == 'I') && !coletando) {
                PORTB |= (1 << PORTB5);    // Acende LED
                amostras_enviadas = 0;
                TCNT1 = 0;                 // Zera contador do Timer1
                TIFR1 = (1 << OCF1A);      // Limpa flag pendente
                flag_amostrar = 0;
                coletando = 1;
            } else if ((cmd == 'p' || cmd == 'P') && coletando) {
                coletando = 0;
                break;
            }
        }

        if (flag_amostrar) {
            flag_amostrar = 0;

            uint16_t leitura = ADC_read_ch0();
            UART_tx_u16(leitura);
            amostras_enviadas++;

            if (amostras_enviadas >= TOTAL_AMOSTRAS) {
                coletando = 0;
                break;
            }
        }
    }

    TIMSK1 = 0x00;              // Desabilita interrupcoes do Timer1
    PORTB &= ~(1 << PORTB5);    // Apaga LED
    UART_str("FIM\n");          // Sinaliza termino para o PowerShell

    while (1) {
    }

    return 0;
}