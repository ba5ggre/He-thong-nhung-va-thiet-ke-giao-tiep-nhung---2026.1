#ifndef __STATS_H__
#define __STATS_H__

void print_statistics(unsigned char minimum, unsigned char maximum, unsigned char mean, unsigned char median);
void print_array(unsigned char * array, unsigned int count);
unsigned char find_median(unsigned char * array, unsigned int count);
unsigned char find_mean(unsigned char * array, unsigned int count);
unsigned char find_maximum(unsigned char * array, unsigned int count);
unsigned char find_minimum(unsigned char * array, unsigned int count);
void sort_array(unsigned char * array, unsigned int count);

#endif
