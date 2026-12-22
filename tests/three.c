#define main prior_tests
#include "line.c"
#undef main
int main(void){
 for(int slow=0;slow<2;slow++){
    init();char cmd[24]="L096016B40064";sprintf(cmd+13,"%04X",crc16(cmd));
    Line_Command(cmd); Line_Command("K0064");assert(line.state==LINE_ALIGN);
    int warned=0;
    while(busy()){
        char msg[8];t+=40;q.ms=t;
        sprintf(msg,"K%04X",t&65535);Line_Command(msg);
        // 两个独立合成场景，理想跟随以及前段仅能以 3 mm/s 爬行。
        float speed=slow && t<5000?clamp(move,.003f):move;
        q.x+=speed*.04f;
        Line_Update(speed);warned|=line.slow;
    }
    printf("simulation 2.4m 0.20m/s slow_start=%d warning=%d state=%u x=%.6f sp=%.6f\n",slow,warned,line.state,q.x,move);
    assert(line.state==LINE_DONE && warned==slow && !move);
 }
}
