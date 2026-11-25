#ifndef ENCODER_H
#define ENCODER_H

int enc_init(void);
int enc_get_count(int encoder);
double enc_get_speed(int encoder);
long enc_heartbeat(int encoder);   // worker loop passes so far; grows at least every 50 ms while the thread lives
int enc_cleanup(void);

#endif
