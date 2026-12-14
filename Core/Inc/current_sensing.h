#ifndef INC_CURRENT_SENSING_H_
#define INC_CURRENT_SENSING_H_

void initialize_current_sensing();
void reset_adc();
void begin_adc();
char save_adc_result();
char get_current(double current[3]);


#endif /* INC_CURRENT_SENSING_H_ */
