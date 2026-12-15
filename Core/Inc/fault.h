/*
 * fault.h
 *
 *  Created on: Dec 14, 2026
 *      Author: zhouh
 */

#ifndef INC_FAULT_H_
#define INC_FAULT_H_


// Fault Name
#define FAULT_OVERCURRENT 1
#define FAULT_ADC 2
#define FAULT_HALL_SENSOR 3

extern unsigned long fault_flags_p0;
extern unsigned long fault_flags_p1;
extern unsigned long fault_flags_p2;

void init_faults();
void record_fault(unsigned int fault_name);
void clear_fault(unsigned int fault_name);


#endif /* INC_FAULT_H_ */
