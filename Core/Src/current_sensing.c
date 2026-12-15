#include "current_sensing.h"
#include "stm32h7xx_hal.h"

const float vcc = 3.3;
const float shunt_resistance = 0.0005;
const float op_amp_gain = 50;
const double max_current = 180; // vcc / 2.0 / op_amp_gain / shunt_resistance;

uint32_t initial_adc_result[3];
uint32_t adc_result[2];
double current_coef[2];

static char adc_state = RESET;

#define RESET 0
#define STARTED 1
#define FINISHED 2

extern ADC_HandleTypeDef hadc1, hadc2;


void begin_adc()
{
	adc_state = STARTED;
	HAL_ADC_Start(&hadc1);
	HAL_ADC_Start(&hadc2);
}

char save_adc_result()
{
	if (adc_state == FINISHED) return 1;
	const int timeout = 1000;
	int i = 0;
	for (i = 0; i < timeout && (!(ADC1->ISR & ADC_ISR_EOC_Msk) || !(ADC2->ISR & ADC_ISR_EOC_Msk)); ++i);
	if (i >= timeout)
	{
		return 0;
	}
	adc_result[0] = ADC1->DR;
	adc_result[1] = ADC2->DR;
	HAL_ADC_Stop(&hadc1);
	HAL_ADC_Stop(&hadc2);
	adc_state = FINISHED;
	return 1;
}

char do_adc()
{
	begin_adc();
	return save_adc_result();
}

void initialize_current_sensing()
{
	HAL_Delay(500);
	do_adc();
	for (int i = 0; i < 2; ++i)
	{
		initial_adc_result[i] = adc_result[i];
		current_coef[i] = max_current / initial_adc_result[i];
	}
	reset_adc();
}

void reset_adc()
{
	adc_state = RESET;
	adc_result[0];
	adc_result[1];
}

char get_current(double current[3])
{
	char success;
	if (adc_state == RESET)
	{
		begin_adc();
	}
	success = save_adc_result();
	// do_adc();
	if (!success) return 0;

	current[0] = ((int)adc_result[0] - (int)initial_adc_result[0]) * current_coef[0];
	current[1] = ((int)adc_result[1] - (int)initial_adc_result[1]) * current_coef[1];
	current[2] = 0 - current[0] - current[1];

	return 1;
}
