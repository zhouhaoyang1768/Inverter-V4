#include "fault.h"

// Flags
unsigned long fault_flags_p0;
unsigned long fault_flags_p1;
unsigned long fault_flags_p2;




// Fault counters
#define FAULT_COUNTER_LEN 4

unsigned int fault_counters[FAULT_COUNTER_LEN] = {0};
unsigned int maximum_allowed_num_faults[FAULT_COUNTER_LEN] =
{
		[FAULT_OVERCURRENT] = 3,
		[FAULT_ADC]         = 2,
		[FAULT_HALL_SENSOR] = 3
};



void init_faults()
{
	int i;

	fault_flags_p0 = 0;
	fault_flags_p1 = 0;
	fault_flags_p2 = 0;

	for (i = 0; i < FAULT_COUNTER_LEN; ++i)
	{
		fault_counters[i] = 0;
	}
}

void record_fault(unsigned int fault_name)
{
	if (fault_counters[fault_name] <= maximum_allowed_num_faults[fault_name])
	{
		++fault_counters[fault_name];
	}

	if (fault_counters[fault_name] > maximum_allowed_num_faults[fault_name])
	{
		fault_flags_p0 |= 1 << fault_name;
	}
}


void clear_fault(unsigned int fault_name)
{
	fault_counters[fault_name] = 0;
}
