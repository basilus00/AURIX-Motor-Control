#include <18F25K40.h>
#device ADC=10
#fuses NOMCLR, NOBROWNOUT, NOPUT, NOLVP, NOWDT, NOPPS1WAY
#use delay(internal=64MHz)
#use fast_io(C)

// ---------- Entrées ----------
#define HALL_A   PIN_A0
#define HALL_B   PIN_A1
#define HALL_C   PIN_A2
#define POT_CH   3

// ---------- Sorties HIGH-SIDE (PWM routé dynamiquement) ----------
#define AH       PIN_C0
#define BH       PIN_C2
#define CH       PIN_C4

// ---------- Sorties LOW-SIDE ----------
#define AL       PIN_C1
#define BL       PIN_C3
#define CL       PIN_C5
//---------------Frein-----------------
#define Frein       PIN_C6

// ---------- Paramètres PWM ----------
#define T2_DIV       T2_DIV_BY_4
#define PWM_PERIOD   199
#define DUTY_MAX     800
#define DUTY_MIN     200

#byte ANSELC = getenv("SFR:ANSELC")

// Identifiants
#define PIN_AH   0
#define PIN_BH   1
#define PIN_CH   2
#define PIN_NONE 0xFF

int8 hall, last_hall = 0xFF;
int16 pot, duty = DUTY_MIN;
int8 current_pin = PIN_NONE;

// ---------- Lecture Hall ----------
int8 read_hall(void) {
    int8 h = 0;
    //if (input(HALL_A)) h |= 0x01;
    //if (input(HALL_B)) h |= 0x02;
    //if (input(HALL_C)) h |= 0x04;
    h=input_a() & 0x07;
    return h;
}

// ---------- Tout OFF (low-side) ----------
void all_off(void) 
{
   // 1) Arrêt du module : sortie CCP1 = 0 partout
   pin_select("PWM3OUT", PIN_C0, FALSE, FALSE);
   pin_select("PWM3OUT", PIN_C2, FALSE, FALSE);
   pin_select("PWM3OUT", PIN_C4, FALSE, FALSE);
   output_c(0x00);
}

// ---------- Aiguiller CCP1 ----------
// Une pin reçoit CCP1OUT, les deux autres sont parquées sur PWM3OUT (duty 0 = bas)
void route_pwm_to(int8 pin_id) {
    if (pin_id == current_pin) return;

    switch (pin_id) {
        case PIN_AH:
            pin_select("CCP1OUT", PIN_C0, FALSE, FALSE);
            pin_select("PWM3OUT", PIN_C2, FALSE, FALSE);
            pin_select("PWM3OUT", PIN_C4, FALSE, FALSE);
            break;
        case PIN_BH:
            pin_select("PWM3OUT", PIN_C0, FALSE, FALSE);
            pin_select("CCP1OUT", PIN_C2, FALSE, FALSE);
            pin_select("PWM3OUT", PIN_C4, FALSE, FALSE);
            break;
        case PIN_CH:
            pin_select("PWM3OUT", PIN_C0, FALSE, FALSE);
            pin_select("PWM3OUT", PIN_C2, FALSE, FALSE);
            pin_select("CCP1OUT", PIN_C4, FALSE, FALSE);
            break;
        default: break;
    }

    current_pin = pin_id;
}

void main(void) 
{
   output_c(0x00);
   set_tris_c(0xc0);
   set_tris_a(0xFF);
   //ANSELC = 0;
   port_a_pullups(0x07);
   port_c_pullups(0x40);
   
   setup_adc(ADC_CLOCK_DIV_64 | ADC_TAD_MUL_8);
   setup_adc_ports(sAN3 | VSS_VDD);
   set_adc_channel(POT_CH);
   //delay_ms(2);
   
   setup_timer_2(T2_DIV | T2_CLK_INTERNAL, PWM_PERIOD, 1);
   //setup_ccp1(CCP_OFF);
   
   // PWM3 : module de parking, duty 0 = niveau bas permanent
   setup_pwm3(PWM_ENABLED | PWM_ACTIVE_LOW);
   set_pwm3_duty(0);
   
   // Déverrouillage PPS une seule fois, jamais reverrouillé
   // Les 3 high-side démarrent parquées à 0
   pin_select("PWM3OUT", PIN_C0, TRUE, FALSE);
   pin_select("PWM3OUT", PIN_C2, FALSE, FALSE);
   pin_select("PWM3OUT", PIN_C4, FALSE, FALSE);
   // Précharge bootstrap (high-side à 0)
   output_c(0x2A);// AL,BL et CL au neveau 1
   delay_ms(20);
   all_off();
   current_pin = PIN_NONE;
   last_hall = 0xFF;
   while (TRUE) 
   {
      if(input(Frein))
      {
         pot  = read_adc();
         if(pot<103) duty=0;// tension entree < 0.5V
         if(pot>= 103 && pot< 921 ) duty= (int16)(((int32)(pot-103)*DUTY_MAX)/921);
         if(pot>= 923) duty = DUTY_MAX;
         
         hall = read_hall();
         if (hall != last_hall) 
         {
            last_hall = hall;
               
            all_off();
            delay_us(2);
            //Aiguillage + low-side
            switch (hall) 
            {
               case 0b001: route_pwm_to(PIN_AH); output_high(BL); break;
               case 0b011: route_pwm_to(PIN_AH); output_high(CL); break;
               case 0b010: route_pwm_to(PIN_BH); output_high(CL); break;
               case 0b110: route_pwm_to(PIN_BH); output_high(AL); break;
               case 0b100: route_pwm_to(PIN_CH); output_high(AL); break;
               case 0b101: route_pwm_to(PIN_CH); output_high(BL); break;
               default:    all_off(); break;
            }
         }
         //Mise a jour duty
         set_pwm1_duty(duty);
      }
      else 
      {
         //all_off();
         set_pwm1_duty(50);
         pin_select("CCP1OUT", PIN_C0, FALSE, FALSE);
         pin_select("CCP1OUT", PIN_C2, FALSE, FALSE);
         pin_select("CCP1OUT", PIN_C4, FALSE, FALSE);
      }
   }
}
