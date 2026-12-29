
#include <stdbool.h>
#include <stdint.h>
#include <assert.h>
#define ESP_OK 0
#define pdMS_TO_TICKS(t) (t)
typedef struct {int r,g,b;} p4_rgb_t;
typedef struct {bool pressed;} p4_panel_sample_t;
static int now,mode;
int gpio_get_level(int pin){
 if(pin!=4) return 0;
 switch(mode){
 case 0:return 1;
 case 1:return 0;
 case 2:return now<400||now>=1300;
 case 3:return now<400||now>=2800;
 case 4:return now<400;
 case 5:return now>=2600;
 }
 return 0;
}
int p4_panel_poll(p4_panel_sample_t *p){p->pressed=!gpio_get_level(4);return now<7000?0:1;}
int64_t esp_timer_get_time(void){return now*1000;}
void vTaskDelay(int t){now+=t;}
void p4_panel_show(p4_rgb_t a,p4_rgb_t b){(void)a;(void)b;}
enum {EN1=28,EN2=33,BUTTON=4};
static bool gates(int level)
{
    return gpio_get_level(EN1)==level && gpio_get_level(EN2)==level;
}

static void light(p4_rgb_t c)
{
    p4_panel_show(c,c);
}

// Require a fresh press after a stable release. A stuck button cannot arm.
static bool arm(void)
{
    int released=0;
    int64_t since=0;
    bool ready=false;
    for (;;) {
        p4_panel_sample_t panel;
        if (!gates(0) || p4_panel_poll(&panel)!=ESP_OK) return false;
        int64_t now=esp_timer_get_time();
        if (released<100) {
            released=gpio_get_level(BUTTON) && !panel.pressed ? released+1 : 0;
        } else if (panel.pressed) {
            if (!since) since=now;
            if (now-since>5000000) return false;
            if (!ready && now-since>=2000000) {
                ready=true;
                light((p4_rgb_t){16,8,0});
            }
        } else if (ready) {
            return gpio_get_level(BUTTON)!=0;
        } else {
            since=0;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}


int main(void){
 for(mode=0;mode<6;mode++){now=0;assert(arm()==(mode==3));}
}
