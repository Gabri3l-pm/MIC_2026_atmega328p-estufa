/*
*main.c
*
*Create: 12/06/2026 4:20:15 PM
* Author: Gabriel Demossi P. Machado, Lucas Cechin Mário
*/

#define F_CPU 16000000
#include <avr/io.h> //Mapeamento dos registradores || No microship studio #include <xc.h>

void config_BOTOES(void){
    // Configura PC0 e PC1 como entradas
    DDRC &= ~((1 << PC0) | (1 << PC1));

    // Habilita os resistores internos de pull-up
    PORTC |= (1 << PC0) | (1 << PC1);
}

void config_BUZZER(void){
    DDRB |= (1 << PB0); //Configura PB0 como saída
    PORTB &= ~(1 << PB0); // Coloca PB0 em nível lógico LOW (0)
    //PB0 é o pino 8 do arduíno, para chegar ao buzzer da bancada PIC-2377, é necessário realizar a conexão no pino CH1-6
}

void main(void){

      config_BOTOES();
      config_BUZZER();
      while(1){
          // Verifica se PC0 foi pressionado para aumentar o setpoint
            if(!(PINC & (1 << PC0))){
                PORTB |= (1 << PB0);
                // Aguarda o botão ser solto
                while(!(PINC & (1 << PC0)));
                PORTB &= ~(1 << PB0);
            }

            // Verifica se PC1 foi pressionado para diminuir o setpoint
            if(!(PINC & (1 << PC1))){

                PORTB |= (1 << PB0);
                // Aguarda o botão ser solto
                while(!(PINC & (1 << PC1)));
                PORTB &= ~(1 << PB0);
            }
        }
    }

}
