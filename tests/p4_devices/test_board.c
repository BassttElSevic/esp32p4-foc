// Build the actual drivers in one test translation unit, sharing a fake board.
#include "fake_idf.h"
#include <stdio.h>
#include "wheel_math.c"
#include "wheel.c"
#include "imu.c"
#include "devices.c"
#include "panel.c"

#define OK(call) assert((call)==ESP_OK)
static void angle(int i, uint16_t raw) {
    devices[i].regs[0x0b]=0x33; // magnet detected, weak field advisory
    devices[i].regs[0x0c]=raw>>8;
    devices[i].regs[0x0d]=raw&255;
}
static void assert_off(void) { assert(!gpio[28] && !gpio[33]); }
static void test_board(void)
{
    p4_sample_t s={0};
    assert(p4_devices_read(&s)==ESP_ERR_INVALID_STATE);
    assert(!p4_devices_imu_id());
    assert(p4_devices_read_imu_fresh(&s.imu)==ESP_ERR_INVALID_STATE);
    assert(p4_devices_init()==ESP_ERR_INVALID_RESPONSE); // wrong WHO_AM_I
    assert_off();
    assert(!buses[0].devices && !buses[1].devices && !tick);
    OK(p4_devices_init_wheels());
    assert(buses[0].devices==1 && buses[1].devices==1 && !devices[2].bus);
    angle(0,0); angle(1,4095);
    OK(p4_wheel_read(P4_M1,&s.wheel[0]));
    OK(p4_wheel_read(P4_M2,&s.wheel[1]));
    assert(p4_devices_read_imu(&s.imu)==ESP_ERR_INVALID_STATE);
    assert_off();
    OK(p4_devices_deinit());
    devices[2].regs[0x75]=0x68;
    devices[2].regs[0x1d]=0xa5; // The 6050 does not have ACCEL_CONFIG2.
    mv[5]=100;
    assert(p4_devices_init()!=ESP_OK);
    assert_off();
    mv[5]=1650;
    OK(p4_devices_init());
    assert(p4_devices_init()==ESP_ERR_INVALID_STATE);
    assert(buses[0].devices==1 && buses[1].devices==2);
    assert(!memcmp(pwm_gpio,(int[]){31,30,29,27,32,26},sizeof(pwm_gpio)));
    assert_off();
    assert(p4_wheel_enable(P4_M1)==ESP_ERR_INVALID_STATE);
    assert(p4_wheel_read(P4_WHEEL_COUNT,&s.wheel[0])==ESP_ERR_INVALID_ARG);
    assert(p4_devices_imu_id()==0x68);
    assert(!memcmp(devices[2].regs+0x19,(uint8_t[]){0,3,8,8,0xa5},5));
    assert(devices[2].regs[0x38]==1);
    const uint8_t frame[] = {0x20,0,0xe0,0,0,0,1,0x54,0,131,0xff,125,0,0};
    memcpy(devices[2].regs+0x3b, frame, sizeof(frame));
    OK(p4_devices_set_gyro_bias((float[]){0,0,0.25f}));
    assert(p4_devices_set_gyro_bias((float[]){1,NAN,0})==ESP_ERR_INVALID_ARG);
    angle(0,4094); angle(1,2);
    OK(p4_devices_read(&s));
    assert(!s.wheel[0].speed_valid && !s.wheel[1].speed_valid);
    assert(s.wheel[0].current_ma[0]==0 && s.wheel[1].current_ma[1]==0);
    assert(fabsf(s.imu.accel_m_s2[0]-9.80665f)<1e-5f && s.imu.accel_m_s2[1]<-9.80f);
    assert(fabsf(s.imu.temperature_c-37.53f)<1e-4f);
    assert(fabsf(s.imu.gyro_rad_s[0]-0.0349066f)<1e-5f);
    assert(s.imu.gyro_rad_s[1]<-0.0349f && s.imu.gyro_rad_s[2]==-0.25f);
    angle(0,2); angle(1,4094);
    mv[6]+=75; mv[7]-=30;
    clock_us+=10000;
    OK(p4_devices_read(&s));
    assert(s.wheel[0].speed_valid && s.wheel[1].speed_valid);
    assert(fabsf(s.wheel[0].speed_rad_s-0.613592f)<1e-5f);
    assert(fabsf(s.wheel[1].speed_rad_s+0.613592f)<1e-5f);
    assert(s.wheel[1].current_ma[0]==100 && s.wheel[1].current_ma[1]==-40);
    assert(s.wheel[1].current_ma[2]==-60);
    assert(p4_wheel_set_dq(P4_M1,0,0.1f,0)==ESP_ERR_INVALID_STATE);
    assert(duty_count[0]==512);
    OK(p4_wheel_enable(P4_M2));
    assert(gpio[33] && !gpio[28]);
    OK(p4_wheel_set_dq(P4_M2,0,0.125f,0));
    assert(!memcmp(duty_count,(int[]){512,512,512,640,448,448},sizeof(duty_count)));
    OK(p4_wheel_enable(P4_M1));
    assert(gpio[28] && gpio[33]);
    missing=&devices[2];
    s.wheel[0].raw_angle=123;
    assert(p4_devices_read(&s)==ESP_ERR_TIMEOUT && s.wheel[0].raw_angle==123);
    assert_off();
    missing=NULL;
    OK(p4_devices_read(&s));
    OK(p4_wheel_enable(P4_M2));
    assert(duty_count[3]==512);
    assert(p4_wheel_set_dq(P4_M2,NAN,0,0)!=ESP_OK);
    assert_off();
    OK(p4_wheel_enable(P4_M1));
    assert(p4_wheel_set_dq(P4_M1,0,0.3f,0.3f)!=ESP_OK);
    assert_off();
    OK(p4_wheel_enable(P4_M1));
    pwm_fail=1;
    assert(p4_wheel_set_dq(P4_M1,0,0,0.1f)==ESP_FAIL);
    pwm_fail=-1;
    assert_off();
    OK(p4_wheel_enable(P4_M2));
    clock_us+=25000;
    OK(p4_devices_read(&s)); // Sampling alone must not extend a drive command.
    clock_us+=26000;
    tick(NULL);
    assert_off();
    assert(p4_wheel_set_dq(P4_M2,0,0,0.1f)!=ESP_OK);
    clock_us+=51000;
    OK(p4_devices_read(&s));
    assert(!s.wheel[1].speed_valid);
    OK(p4_wheel_enable(P4_M1));
    devices[1].regs[0x0b]=0;
    assert(p4_devices_read(&s)==ESP_ERR_NOT_FOUND);
    assert_off();
    angle(1,10);
    OK(p4_devices_read(&s));
    assert(!s.wheel[1].speed_valid);
    OK(p4_wheel_enable(P4_M2));
    mv[4]=2800;
    assert(p4_devices_read(&s)!=ESP_OK);
    assert_off();
    mv[4]=1640;
    OK(p4_devices_read(&s));
    OK(p4_wheel_enable(P4_M1));
    missing=&devices[0];
    assert(p4_wheel_read(P4_M1,&s.wheel[0])==ESP_ERR_TIMEOUT);
    missing=NULL;
    assert_off();
    assert(p4_wheel_enable(P4_M1)==ESP_ERR_INVALID_STATE);
    OK(p4_devices_read(&s));
    assert(!s.wheel[0].speed_valid);
    OK(p4_devices_deinit());
    assert(!buses[0].devices && !buses[1].devices && !tick);
    OK(p4_devices_init());
    OK(p4_devices_deinit());
}

static void test_mpu6500(void)
{
    uint8_t *reg=devices[2].regs;
    reg[0x75]=0x70;
    for (int i=0;i<2;i++) {
        bad_imu_reg=i ? 0x1d : 0x38;
        assert(p4_devices_init()==ESP_ERR_INVALID_RESPONSE);
        assert_off();
        assert(!p4_devices_imu_id() && !buses[0].devices && !buses[1].devices && !tick);
    }
    bad_imu_reg=-1;
    OK(p4_devices_init());
    assert(p4_devices_imu_id()==0x70);
    assert(!memcmp(reg+0x19,(uint8_t[]){0,3,8,8,3},5) && reg[0x38]==1);
    const uint8_t frame[]={0x20,0,0,0,0,0,0xf9,0x70,0xff,125,0,0,0,0};
    memcpy(reg+0x3b,frame,sizeof(frame));
    p4_imu_sample_t sample;
    reg[0x3a]=1;
    OK(p4_devices_read_imu_fresh(&sample));
    assert(fabsf(sample.temperature_c-(21.0f-1680.0f/333.87f))<1e-4f);
    assert(fabsf(sample.accel_m_s2[0]-9.80665f)<1e-5f);
    assert(fabsf(sample.gyro_rad_s[0]+0.0349066f)<1e-5f);
    p4_wheel_sample_t wheel;
    for (int i=0;i<2;i++) {
        angle(i,100);
        OK(p4_wheel_read(i,&wheel));
        OK(p4_wheel_enable(i));
    }
    int64_t first=sample.timestamp_us;
    clock_us+=5000;
    reg[0x3b]=0;
    assert(p4_devices_read_imu_fresh(&sample)==ESP_ERR_NOT_FOUND);
    assert(sample.timestamp_us==first && sample.accel_m_s2[0]>9.8f);
    assert(gpio[28] && gpio[33]);
    reg[0x3a]=1;
    OK(p4_devices_read_imu(&sample));
    assert(sample.timestamp_us==clock_us && sample.accel_m_s2[0]==0);
    assert(p4_devices_read_imu_fresh(&sample)==ESP_ERR_NOT_FOUND);
    reg[0x3a]=1;
    OK(p4_devices_read_imu_fresh(&sample));
    missing=&devices[2];
    assert(p4_devices_read_imu_fresh(&sample)==ESP_ERR_TIMEOUT);
    assert_off();
    missing=NULL;
    OK(p4_devices_deinit());
    assert(!p4_devices_imu_id());
}

static void test_panel(void)
{
    gpio[4]=1;
    OK(p4_panel_init());
    p4_panel_sample_t s;
    const int ab[]={2,3,1,0};
    for(int i=0;i<4;i++) {
        gpio[2]=ab[i]>>1; gpio[3]=ab[i]&1;
        OK(p4_panel_poll(&s));
    }
    assert(s.steps==4 && !s.pressed);
    gpio[4]=0;
    OK(p4_panel_poll(&s));
    assert(!s.pressed);
    clock_us+=20000;
    OK(p4_panel_poll(&s));
    assert(s.pressed);
    OK(p4_panel_show((p4_rgb_t){1,2,3},(p4_rgb_t){4,5,6}));
    assert(!memcmp(led_bytes,(uint8_t[]){2,1,3,5,4,6},6));
    OK(p4_panel_deinit());
}
int main(void) {
    test_board();
    test_mpu6500();
    test_panel();
    puts("p4_devices: wheel, fault, IMU and panel checks passed");
    return 0;
}
