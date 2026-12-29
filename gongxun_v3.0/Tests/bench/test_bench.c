/* Exercise the real IRQ handlers, ring buffers, application and protocol
 * parsers with deterministic incoming bytes. No serial device is opened. */
#include "stm32f407xx.h"
#include "bench.h"
#include "debug_arm.h"
#include "motor_bus.h"
#include "axis_pack.h"
#include "debug_motion.h"
#include "dispatch.h"
#include "attitude.h"
#include "axes.h"
#include "robot_config.h"
void Runtime_Lock(void) {}
void Runtime_Unlock(void) {}
#include "board.h"
#include "serial.h"
#include "servo_pwm.h"
#include <assert.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

USART_TypeDef usarts[6];
TIM_TypeDef timers[2];
GPIO_TypeDef gpios[4];
RCC_TypeDef rcc;
static uint32_t tick, toggles;
static uint8_t bytes[1025];

/* Deterministic replacements for FreeRTOS handoffs. Execute the real
 * controllers and mission state transitions, with no motor port access. */
static bool simulate_timeout;
static uint32_t control_delay;
static Mission reviews[12];
static unsigned review_count;

bool Dispatch_Control(const DriveCycle *cycle, DriveOutput *output)
{
    if (simulate_timeout) return false;
    tick += control_delay;
    Drive_Update(cycle, output);
    return true;
}

bool Dispatch_SubmitCode(const MissionInput *input)
{
    Mission *review;
    if (review_count == 12U) return false;
    review = &reviews[review_count++];
    Mission_Reset(review);
    assert(Mission_Receive(review, input));
    Mission_Step(review);
    return true;
}

bool Dispatch_TakeReview(Mission *review)
{
    if (!review_count) return false;
    *review = reviews[0];
    --review_count;
    memmove(reviews, reviews + 1, review_count * sizeof(*reviews));
    return true;
}

static void check_mission(void)
{
    Mission mission;
    MissionInput input = {"156+123+516+231"};
    Mission_Reset(&mission);
    assert(mission.phase == MISSION_WAIT_CODE);
    assert(Mission_Receive(&mission, &input));
    input.text[0] = '0';
    assert(mission.phase == MISSION_CHECK_CODE && !Mission_Receive(&mission, &input));
    Mission_Step(&mission);
    assert(mission.phase == MISSION_VALID && !Mission_Receive(&mission, &input));
    assert(mission.plan.storage[1][0] == 2 && mission.plan.storage[1][1] == 1 &&
           mission.plan.storage[1][2] == 3);
    Mission_Reset(&mission);
    assert(Mission_Receive(&mission, &input));
    Mission_Step(&mission);
    assert(mission.phase == MISSION_REJECTED && !mission.plan.storage[1][0]);
    Mission_Reset(&mission);
    memset(input.text, '1', sizeof(input.text));
    assert(Mission_Receive(&mission, &input));
    Mission_Step(&mission);
    assert(mission.phase == MISSION_REJECTED);
}

uint32_t Board_Millis(void) { return tick; }
uint32_t Board_ResetFlags(void) { return 0; }
static bool cold_boot;
bool Board_PowerOn(void) { return cold_boot; }
static bool sim_led;
void Board_ToggleLed(void) { sim_led = !sim_led; toggles++; }
void Board_SetLed(bool on) { sim_led = on; }

static uint32_t sim_bkp[4];
static uint32_t sim_flash[64][4];
static bool sim_flash_inited;

static void sim_flash_init_once(void)
{
    if (!sim_flash_inited) {
        memset(sim_flash, 0xFF, sizeof(sim_flash));
        sim_flash_inited = true;
    }
}

void Board_FaultSave(const uint32_t words[4])
{
    unsigned i;
    sim_flash_init_once();
    memcpy(sim_bkp, words, sizeof(sim_bkp));
    for (i = 0; i < 64U; ++i) {
        if (sim_flash[i][0] == 0xFFFFFFFFU) {
            memcpy(sim_flash[i], words, sizeof(sim_bkp));
            break;
        }
    }
}

bool Board_FaultLoad(uint32_t words[4])
{
    int i, found = -1;
    sim_flash_init_once();
    for (i = 0; i < 64; ++i) {
        if (sim_flash[i][0] == 0xFFFFFFFFU) break;
        if ((sim_flash[i][0] >> 24) == 0xA5U) found = i;
    }
    if ((sim_bkp[0] >> 24) == 0xA5U &&
        (found < 0 || (int16_t)((uint16_t)sim_bkp[0] - (uint16_t)sim_flash[found][0]) > 0)) {
        memcpy(words, sim_bkp, sizeof(sim_bkp));
        return true;
    }
    if (found >= 0) {
        memcpy(words, sim_flash[found], sizeof(sim_bkp));
        return true;
    }
    return false;
}

void Board_FaultClear(void)
{
    sim_flash_init_once();
    memset(sim_bkp, 0, sizeof(sim_bkp));
    memset(sim_flash, 0xFF, sizeof(sim_flash));
}

void USART1_IRQHandler(void);
void USART2_IRQHandler(void);
void USART3_IRQHandler(void);
void UART4_IRQHandler(void);
void UART5_IRQHandler(void);
void USART6_IRQHandler(void);
static void (*const irq[])(void) = {
    USART1_IRQHandler, USART2_IRQHandler, USART3_IRQHandler,
    UART4_IRQHandler, UART5_IRQHandler, USART6_IRQHandler
};

static void inject(Port port, const void *data, size_t n)
{
    const uint8_t *in = data;
    assert(usarts[port].CR1 & USART_CR1_RE);
    while (n--) {
        usarts[port].SR = USART_SR_RXNE;
        usarts[port].DR = *in++;
        irq[port]();
    }
    usarts[port].SR = USART_SR_TC; /* RX does not clear completed TX */
}

static size_t drain(Port port)
{
    USART_TypeDef *u = &usarts[port];
    size_t n = 0;
    while (u->CR1 & USART_CR1_TXEIE) {
        u->SR = USART_SR_TXE;
        irq[port]();
        if (u->CR1 & USART_CR1_TXEIE) {
            assert(n < sizeof(bytes)-1);
            bytes[n++] = (uint8_t)u->DR;
        }
    }
    u->SR = USART_SR_TC;
    bytes[n] = 0;
    return n;
}

static void command(const char *line, const char *match)
{
    inject(PORT_DEBUG, line, strlen(line));
    MotorBus_Poll(tick);
    Attitude_Poll(tick);
    Bench_Poll();
    MotorBus_Poll(tick);
    DebugMotion_Report();
    drain(PORT_DEBUG);
    if (!strstr((char *)bytes, match)) {
        fprintf(stderr, "Input %s expected '%s', got '%s'\n", line, match, bytes);
        assert(0);
    }
}

static void check_boot(void)
{
    unsigned p;
    assert(Serial_Open(PORT_DEBUG, DEBUG_BAUD));
    Bench_Init();
    command("", "BOOT GONGXUN");
    assert(USART1->BRR == 729U && GPIOA->MODER == ((2U << 18) | (2U << 20)));
    assert(GPIOA->AFR[1] == ((7U << 4) | (7U << 8)));
    assert(GPIOA->PUPDR == ((1U << 18) | (1U << 20)));
    assert(RCC->APB2ENR & RCC_APB2ENR_USART1EN);
    command("ping\r\n", "PONG");
    command("help\n", "move <f/b/l/r>");
    assert(strstr((char *)bytes, "screen test") && strstr((char *)bytes, "arm <5..7>"));
    assert(strstr((char *)bytes,"spin 1..4") && strstr((char *)bytes,"fold <hash>"));
    assert(strstr((char *)bytes,"chassis/go/stop") && Serial_Stats(PORT_DEBUG).tx_rejected == 0);
    command("status\n", "clock=PLL sys=168000000");
    tick = 500;
    command("", "");
    assert(toggles == 1);
    tick = 1000;
    command("", "ALIVE 1000");
    command("alive off\n", "OK");
    command("code 156+123+516+231\n", "storage2=213");
    command("code 156+123+516+233\n", "ERR task");
    command("pwm 1 1500\n", "ERR PWM disabled");
    for (p = 0; p < PWM_COUNT; ++p) assert(!Servo_Pulse((PwmPort)p, 1500, tick));
    assert(!TIM3->CR1 && !TIM4->CR1 && !GPIOB->MODER);
    for (p = 1; p < PORT_COUNT; ++p) assert(!usarts[p].CR1);
}

static void check_console_and_qr(void)
{
    const char scan[] = "zdt 1 ver\r\n156+123+516+231\r\n";
    uint8_t junk[1024];
    memset(junk,'a',sizeof(junk));
    inject(PORT_DEBUG, junk, 80);
    command("zdt 1 ver\n", "ERR port=1 ");
    command("zdt ", "");
    tick += 3001;
    command("1 ver\n", "expired");
    command("zdt 99999999999999999999 flags\n", "ERR");
    command("zdt 1 ver extra extra\n", "ERR");
    command("zdt 0 ver\n", "ERR");
    command("zdt 1 move\n", "ERR");
    inject(PORT_DEBUG, junk, sizeof(junk));
    Attitude_Poll(tick);
    Bench_Poll();
    assert(Serial_Stats(PORT_DEBUG).rx_dropped == 1U);
    command("zdt 1 ver\n", "ERR port=");
    command("ping\n", "PONG");
    /* 空闲时串口异常后静默超过 300 ms，下一条合法急停/指令不得被吞掉。 */
    USART1->SR = USART_SR_FE | USART_SR_TC;
    USART1_IRQHandler();
    Bench_Poll();
    tick += 300;
    command("ping\n", "PONG");
    command("qr 9600\n", "QR U12");
    assert(!(USART2->CR1 & USART_CR1_TE) && GPIOD->MODER == (2U << 12) && GPIOD->AFR[0] == (7U << 24));
    inject(PORT_QR, scan, sizeof(scan)-1);
    command("", "storage2=213");
    assert(strstr((char *)bytes, "ERR task") && !USART3->CR1);
}

void Runtime_Report(void) { /* Host-side harness has no scheduler. */ }

static void check_motor(void)
{
    static const uint8_t reply[] = {1,0x3a,0x83,0x6b};
    command("zdt 1 flags\n", "");
    assert(USART3->BRR == 365U);
    command("zdt 2 flags\n", "ERR");
    assert(drain(PORT_MOTOR) == 3 && !memcmp(bytes,"\x01\x3a\x6b",3));
    inject(PORT_MOTOR, reply, sizeof(reply));
    command("", "ZDT id=1 cmd=3A raw=131");
    command("zdt 2 ver\n", "ERR");
    tick += 20;
    command("zdt 2 ver\n", "");
    assert(drain(PORT_MOTOR) == 3 && bytes[0] == 2);
    tick += 51;
    command("", "ERR ZDT id=2 cmd=1F timeout rx=-");
    tick += 20;
    command("zdt 1 flags\n", "");
    assert(drain(PORT_MOTOR) == 3);
    USART3->SR = USART_SR_ORE | USART_SR_TC;
    USART3_IRQHandler();
    command("", "ERR ZDT uart");
    assert(Serial_Stats(PORT_MOTOR).rx_errors == 1);
}

static void check_emm(void)
{
    static const uint8_t ok[] = {1,0x1a,6,0x6b};
    static const uint8_t wrong[] = {1,0x1a,4,0x6b};
    static const uint8_t both[] = {1,0x3c,3,1,0x6b};
    unsigned i;
    AxisTarget t[7]={{AX_SPEED,25,100,0},{AX_SPEED,-25,100,0},
                     {AX_SPEED,25,100,0},{AX_SPEED,-25,100,0},
                     {AX_ABSOLUTE,800,100,20},{AX_ABSOLUTE,-800,100,20},
                     {AX_ABSOLUTE,800,100,20}};
    uint8_t ids[7]={1,2,3,4,5,6,7};
    ZdtBatch group;
    assert(axis_id[ROTATE]==5 && axis_id[LIFT]==6 && axis_id[REACH]==7);
    assert(Axes_Pack(axis_id,t,&group) && group.length==76);
    assert(Axes_Pack(ids,t,&group) && group.length==76);
    ids[LIFT]=0;
    assert(!Axes_Pack(ids,t,&group) && !group.length);
    ids[LIFT]=ids[ROTATE];
    assert(!Axes_Pack(ids,t,&group) && !group.length);
    tick+=30;
    command("jog 5 +\n","ERR");
    command("jog 1 + 0\n","ERR");
    command("jog 1 + 257\n","ERR");
    command("jog 1 +\n","");
    assert(drain(PORT_MOTOR)==3 && bytes[1]==0x1a);
    inject(PORT_MOTOR,wrong,sizeof(wrong));
    command("","");
    tick+=3; command("","ERR ZDT");
    assert(!drain(PORT_MOTOR));
    tick+=10;
    command("jog 1 +\n","");
    assert(drain(PORT_MOTOR)==3 && bytes[1]==0x1a);
    inject(PORT_MOTOR,ok,sizeof(ok));
    command("","");
    tick+=10; command("","");
    assert(drain(PORT_MOTOR)==3 && bytes[1]==0x3c);
    inject(PORT_MOTOR,"\x01\x3c\x03\x81\x6b",5); /* power loss flag */
    command("","ERR ZDT");
    assert(!drain(PORT_MOTOR));
    tick+=10;
    command("jog 1 -\n","");
    assert(drain(PORT_MOTOR)==3 && bytes[1]==0x1a);
    inject(PORT_MOTOR,ok,sizeof(ok));
    command("","");
    tick+=10;
    command("","");
    assert(drain(PORT_MOTOR)==3 && bytes[1]==0x3c);
    inject(PORT_MOTOR,both,sizeof(both));
    command("","");
    tick+=10;
    command("","JOG queued");
    assert(drain(PORT_MOTOR)==13);
    assert(!memcmp(bytes,"\x01\xfd\x01\x00\x0a\x64\x00\x00\x01\x00\x02\x00\x6b",13));
    command("wheels\n","ERR");
    command("stop\n","");
    tick+=4; command("","");
    assert(drain(PORT_MOTOR)==25);
    assert(bytes[0]==0 && bytes[1]==0xaa && bytes[2]==0 && bytes[3]==25 && bytes[24]==0x6b);
    for (i=0;i<4;i++)
        assert(bytes[4+i*5]==i+1 && bytes[5+i*5]==0xfe && bytes[6+i*5]==0x98 &&
               bytes[7+i*5]==0 && bytes[8+i*5]==0x6b);
    command("",""); tick+=5;
    command("","STOP frames");
}


/* Answer the read-only preflight using actual USART3 IRQ bytes. */
static void preflight_stream(unsigned count, unsigned hb, void (*sample)(void))
{
    static const uint8_t commands[] = {0x1a,0x3c,0x16,0x36};
    unsigned wheel,q;
    for (wheel=1;wheel<=4;wheel++) {
        for (q=0;q<count;++q) {
            uint8_t r[8] = {0};
            size_t n;
            bool bad_hb = (q==2 && hb && (hb<80U || hb>500U));
            assert(drain(PORT_MOTOR)==3 && bytes[0]==wheel && bytes[1]==commands[q]);
            r[0]=(uint8_t)wheel;
            r[1]=commands[q];
            if (q==0) { r[2]=6; n=4; }
            else if (q==1) { r[2]=3; r[3]=1; n=5; }
            else if (q==2) { r[4]=(uint8_t)(hb>>8); r[5]=(uint8_t)hb; n=7; }
            else { n=8; }
            r[n-1]=0x6b;
            inject(PORT_MOTOR,r,n);
            command("",bad_hb?"heartbeat":"");
            if (bad_hb) return;
            tick+=6;
            if (sample && (q%2U)) sample();
            command("","");
        }
    }
}

static void preflight(unsigned count, unsigned hb)
{
    preflight_stream(count,hb,NULL);
}

static void verify_stop(void)
{
    unsigned i,j,stops=0;
    for (i=0;i<30;i++) {
        size_t n=drain(PORT_MOTOR);
        if (n) {
            ++stops;
            assert(n==25 && bytes[0]==0 && bytes[1]==0xaa && bytes[2]==0 &&
                   bytes[3]==25 && bytes[24]==0x6b);
            for (j=0;j<4;j++)
                assert(bytes[4+j*5]==j+1 && bytes[5+j*5]==0xfe && bytes[6+j*5]==0x98 &&
                       bytes[7+j*5]==0 && bytes[8+j*5]==0x6b);
        }
        ++tick;
        inject(PORT_MOTOR,"\x00",1); /* RX noise must never starve a stop */
        command("","");
    }
    assert(stops==1);
    tick+=10;
}

static void check_control_timeout(void)
{
    command("manual f 20 live\n", "");
    preflight(3,0);
    assert(drain(PORT_MOTOR)==37 && bytes[5]==0xf6);
    simulate_timeout = true;
    ++tick;
    command("", "ERR DRIVE control timeout");
    simulate_timeout = false;
    verify_stop();
}

/* A valid result can still be too late to authorize a new segment. */
static void check_lease_boundary(void)
{
    uint32_t start = tick;
    unsigned k;
    command("manual f 20\n", "");
    preflight(3,0);
    assert(drain(PORT_MOTOR)==37);
    for (k = 0; k < 10U; ++k) {
        command("", "");
        tick += 20;
        command("", "");
        assert(drain(PORT_MOTOR)==37);
    }
    command("", "");
    tick = start + 299U;
    control_delay = 1;
    command("", "ERR MANUAL keep timeout");
    control_delay = 0;
    verify_stop();
}

static const uint8_t emm_config[] = {
    0x01,0x42,0x21,0x15,0x19,0x02,0x02,0x02,0x00,0x10,0x01,
    0x00,0x04,0xB0,0x0B,0x80,0x0F,0xA0,0x05,0x07,0x01,0x00,
    0x01,0x01,0x00,0x08,0x08,0x98,0x07,0xD0,0x00,0x08,0x6B
};

static void spin_begin(bool bad_cfg)
{
    uint8_t cfg[sizeof(emm_config)];
    const uint8_t replies[][8] = {
        {2,0x1a,6,0x6b}, {2,0x3c,3,3,0x6b}, {2,0x16,0,0,0,0,0x6b},
        {2,0x35,0,0,0,0x6b}, {2,0x36,0,0,0,0,0,0x6b}
    };
    const uint8_t sizes[] = {4,5,7,6,8};
    unsigned i;
    memcpy(cfg,emm_config,sizeof(cfg));
    cfg[0]=cfg[20]=2;
    if (bad_cfg) cfg[9]=8;
    tick+=15;
    command("spin 2 - 1 60\n","");
    assert(drain(PORT_MOTOR)==4 && bytes[0]==2 && bytes[1]==0x42);
    inject(PORT_MOTOR,cfg,sizeof(cfg));
    command("","");
    tick+=7;
    command("",bad_cfg ? "ERR SPIN" : "");
    if (bad_cfg) { assert(!drain(PORT_MOTOR)); return; }
    for (i=0;i<5;i++) {
        assert(drain(PORT_MOTOR)==3 && bytes[0]==2 && bytes[1]==replies[i][1]);
        inject(PORT_MOTOR,replies[i],sizes[i]);
        command("","");
        tick+=7;
        command("",i==4 ? "SPIN begin id=2 dir=- turns=1 rpm=60 ppr=3200 pos=0" : "");
    }
    assert(drain(PORT_MOTOR)==13);
    assert(!memcmp(bytes,"\x02\xfd\x01\x00\x3c\x64\x00\x00\x0c\x80\x02\x00\x6b",13));
    inject(PORT_MOTOR,"\x02\xfd\x02\x6b",4);
    command("","");
}

static void spin_stop(void)
{
    unsigned count=0;
    for (unsigned i=0;i<15;++i) {
        size_t n=drain(PORT_MOTOR);
        if (n) {
            assert(n==5 && !memcmp(bytes,"\x02\xfe\x98\x00\x6b",5));
            ++count;
        }
        ++tick;
        command("","");
    }
    assert(count==1 && MotorBus_Idle());
}

static void check_spin(void)
{
    command("spin 5 + 1 30\n","ERR");
    command("spin 0 + 1 30\n","ERR");
    command("spin 2 + 0 30\n","ERR");
    command("spin 2 + 21 30\n","ERR");
    command("spin 2 + 1 201\n","ERR");
    command("spin 2 + 1 9\n","ERR");
    assert(!drain(PORT_MOTOR));
    spin_begin(true);
    spin_begin(false);
    for (unsigned pair=1;pair<=23;++pair) {
        uint32_t mag=pair<20 ? pair*65536U/20U : 65536U;
        uint8_t speed[6]={2,0x35,1,0,pair<20 ? 60 : 0,0x6b};
        uint8_t pos[8]={2,0x36,1,0,(uint8_t)(mag>>16),(uint8_t)(mag>>8),(uint8_t)mag,0x6b};
        tick+=25; command("keep\n","");
        assert(drain(PORT_MOTOR)==3 && bytes[0]==2 && bytes[1]==0x35);
        inject(PORT_MOTOR,speed,sizeof(speed)); command("","WHEEL id=2 rpm=");
        tick+=25; command("","");
        assert(drain(PORT_MOTOR)==3 && bytes[0]==2 && bytes[1]==0x36);
        inject(PORT_MOTOR,pos,sizeof(pos));
        command("",pair==23 ? "SPIN end id=2 dir=- turns=1 rpm=60 ppr=3200 pos=-65536" : "WHEEL id=2 pos=");
    }
    spin_stop();
    spin_begin(false);
    command("stop\n","");
    spin_stop();
    spin_begin(false);
    tick+=301; command("keep\n","ERR MANUAL keep timeout");
    spin_stop();
    spin_begin(false);
    tick+=25; command("","");
    assert(drain(PORT_MOTOR)==3 && bytes[1]==0x35);
    command("","");
    tick+=46; command("","ERR SPIN feedback");
    spin_stop();
    puts("PASS single wheel: limits, config rejection, unicast, signed position, stop, lease, feedback loss");
}

static void check_drive(void)
{
    unsigned i;
    tick+=20;
    command("zdt 1 cfg\n","");
    assert(drain(PORT_MOTOR)==4 && !memcmp(bytes,"\x01\x42\x6C\x6B",4));
    inject(PORT_MOTOR,emm_config,sizeof(emm_config));
    command("","");
    tick+=10; command("","microsteps=16 response=1");
    command("mix 0 10 0\n","FL=-10 FR=10 RL=10 RR=-10");
    command("mix 0 0 10\n","FL=-10 FR=10 RL=-10 RR=10");
    command("mix -10 0 0\n","FL=-10 FR=-10 RL=-10 RR=-10");
    command("step f 8\n","ERR");
    command("signs +-0+\n","ERR");
    command("signs +-+-\n","RAM only");
    command("step b 257\n","ERR");
    command("drive f 16\n","ERR");
    command("hold cw 2\n","ERR");
    assert(!drain(PORT_MOTOR));
    command("zdt 1 opt\n","");
    assert(drain(PORT_MOTOR)==3 && bytes[1]==0x1a);
    inject(PORT_MOTOR,"\x01\x1a\xee\x6b",4);
    command("","");
    tick+=3;
    command("","cmd=1A driver_EE rx=01 1A EE 6B");
    tick+=10;
    command("wheels\n","");
    preflight(3,100);
    assert(!drain(PORT_MOTOR));
    {
        unsigned direction;
        for (direction=0;direction<2;++direction) {
            command(direction ? "step l 256\n" : "step f\n","");
            preflight(2,0);
            assert(drain(PORT_MOTOR)==57 && bytes[1]==0xaa && bytes[3]==57);
            for (i=0;i<4;i++) {
                const uint8_t *frame = &bytes[4+i*13];
                assert(frame[0]==i+1 && frame[1]==0xfd);
                assert(frame[2]==(direction ? i<2 : i%2)); /* signs +-+- */
                assert(!memcmp(&frame[6],"\x00\x00\x01\x00",4));
            }
            command("","");
            tick+=751; command("","");
            assert(!drain(PORT_MOTOR)); /* keep the position command active */
            tick+=450; command("","");
            verify_stop();
        }
    }

    command("drive f 12\n","");
    preflight(3,20);
    assert(!drain(PORT_MOTOR));
    tick+=10;
    command("hold f 8\n","");
    preflight(3,100);
    assert(!drain(PORT_MOTOR)); /* no fresh yaw */
    command("drive f 12\n","");
    preflight(3,100);
    for (i=0;i<30;i++) {
        assert(drain(PORT_MOTOR)==37 && bytes[1]==0xaa && bytes[3]==37);
        assert(bytes[5]==0xf6 && bytes[7]==0 && bytes[8]<=12);
        if (!i) assert(bytes[8]==2);
        if (i==12) assert(bytes[8]==12);
        if (i==29) assert(bytes[8]==0);
        command("","");
        tick+=20;
        command("","");
    }
    verify_stop();
    command("drive b 8\n","");
    preflight(3,100);
    assert(drain(PORT_MOTOR)==37);
    inject(PORT_MOTOR,"\x01\xf6\xe2\x6b",4);
    command("","ERR motor reply");
    verify_stop();
    command("jog 2 +\n","");
    assert(drain(PORT_MOTOR)==3 && bytes[1]==0x1a);
    command("stop\n","");
    verify_stop();
}

static void check_manual(void)
{
    unsigned i, wheel;
    command("manual ccw 201\n","ERR");
    assert(!drain(PORT_MOTOR));
    command("manual ccw\n","");
    preflight(3,0);
    assert(drain(PORT_MOTOR)==37 && bytes[1]==0xaa && bytes[5]==0xf6);
    for (wheel=0;wheel<4;++wheel) {
        const uint8_t *frame = &bytes[4+8U*wheel];
        assert(frame[2]==1 && frame[4]==5 && frame[5]==100);
    }
    for (i=0;i<15;++i) {
        command("","");
        tick+=20; command(i%5U==0U ? "keep\n" : "","");
        assert(drain(PORT_MOTOR)==37);
    }
    for (i=0;i<15;++i) {
        command("","");
        tick+=20; command("","");
        if (strstr((char *)bytes,"ERR MANUAL keep timeout")) break;
        drain(PORT_MOTOR);
    }
    assert(i<15 && strstr((char *)bytes,"ERR MANUAL keep timeout"));
    verify_stop();
    command("keep\n","");
    assert(!drain(PORT_MOTOR));

    command("manual f 12\n","");
    preflight(3,0);
    assert(drain(PORT_MOTOR)==37 && bytes[8]==5);
    for (wheel=1;wheel<4;++wheel) assert(bytes[8+8U*wheel]==5);
    command("","");
    tick+=20; command("","");
    assert(drain(PORT_MOTOR)==37 && bytes[8]==10);
    command("","");
    tick+=20; command("","");
    assert(drain(PORT_MOTOR)==37 && bytes[8]==12);
    command("stop\n","");
    verify_stop();
    command("keep\n","");
    assert(!drain(PORT_MOTOR));

    command("manual l 60\n","");
    preflight(3,0);
    assert(drain(PORT_MOTOR)==37 && bytes[8]==5);
    command("","");
    tick+=19; command("","");
    assert(!drain(PORT_MOTOR));
    tick++; command("","");
    assert(drain(PORT_MOTOR)==37 && bytes[8]==10);
    command("stop\n","");
    verify_stop();
}

static void check_manual_telemetry(void)
{
    unsigned slot;
    command("manual l 201 live\n","ERR command");
    command("manual l 200 live\n","");
    preflight(3,0);
    for (slot=0;slot<9U;++slot) {
        uint8_t addr = (uint8_t)(slot%8U / 2U + 1U);
        bool position = (slot % 2U) != 0U;
        uint8_t code = position ? 0x36U : 0x35U;
        uint8_t reply[] = {addr,code,1,0,0,0,123,0x6b};
        assert(drain(PORT_MOTOR)==37 && bytes[5]==0xf6);
        command("","");
        tick+=5;
        command("","");
        assert(drain(PORT_MOTOR)==3 && bytes[0]==addr && bytes[1]==code);
        tick++;
        if (slot<8U) {
            if (!position) { reply[4]=24; reply[5]=0x6b; }
            inject(PORT_MOTOR,"\x01\xaa\x02\x6b",4); /* late motion ACK */
            inject(PORT_MOTOR,reply,position ? 8 : 6);
            command("",position ? "pos=-123" : "rpm=-24");
        }
        tick+=19;
        command("keep\n",""); /* a missing readback must not delay motion */
    }
    assert(drain(PORT_MOTOR)==37);
    command("stop\n","");
    verify_stop();
}

static void check_sensors(void)
{
    static const uint8_t angle[] = {0x55,0x53,0,0x40,0,0xe0,0,0x7f,0x55,0,0x9c};
    static const uint8_t gyro[]  = {0x55,0x52,0,0x40,0,0xc0,0,0,0,0,0xa7};
    command("imu on\n", "baud=115200");
    assert(!(USART6->CR1 & USART_CR1_TE) && GPIOC->MODER == (2U << 14) && GPIOC->AFR[0] == (8U << 28));
    inject(PORT_IMU,angle,sizeof(angle));
    command("imu\n", "angle_fresh=1 gyro_fresh=0 roll_md=90000");
    /* Run a real hold request, then stop updating the JY901S. A small positive
     * change in yaw must slow the right side, including across the wrap. */
    {
        static const uint8_t turned[] = {0x55,0x53,0,0x40,0,0xe0,0,0x83,0x55,0,0xa0};
        unsigned i;
        command("hold f 8\n","");
        preflight(3,100);
        assert(drain(PORT_MOTOR)==37 && bytes[8]==bytes[16]);
        inject(PORT_IMU,turned,sizeof(turned));
        command("","");
        for (i=1;i<=7;++i) {
            tick+=20;
            command("","");
            assert(drain(PORT_MOTOR)==37 && bytes[8]>bytes[16]);
            command("","");
        }
        tick+=20;
        command("","ERR DRIVE stale IMU");
        verify_stop();
    }
    tick += 501;
    inject(PORT_IMU,gyro,sizeof(gyro));
    command("imu\n", "angle_fresh=0 gyro_fresh=1");
    command("lidar on\n", "ERR");
    assert(!UART4->CR1 && !UART5->CR1 && !TIM3->CR1 && !TIM4->CR1);
}

static void push_attitude(int angle_raw, int rate_raw)
{
    uint8_t gyro[11] = {0x55,0x52};
    uint8_t angle[11] = {0x55,0x53};
    unsigned i;
    gyro[6]=(uint8_t)rate_raw;
    gyro[7]=(uint8_t)((uint16_t)rate_raw>>8);
    angle[6]=(uint8_t)angle_raw;
    angle[7]=(uint8_t)((uint16_t)angle_raw>>8);
    for (i=0;i<10;++i) {
        gyro[10]+=gyro[i];
        angle[10]+=angle[i];
    }
    inject(PORT_IMU,gyro,sizeof(gyro));
    inject(PORT_IMU,angle,sizeof(angle));
}

static void check_heading_lock(void)
{
    HeadingSample sample = {.has_angle=true, .has_gyro=true,
                            .angle_ms=1U, .gyro_ms=UINT32_MAX-10U};
    assert(Heading_Fresh(&sample,0U)); /* 跨 tick 读取与 32 位回绕 */
    sample.angle_ms = 2U;
    assert(!Heading_Fresh(&sample,0U));
    sample.angle_ms = 0U;
    assert(!Heading_Fresh(&sample,IMU_CONTROL_AGE_MS+1U));
    command("manual cw 20 lock\n","ERR");
    command("manual f 20 xy\n","ERR");
    command("move b 100 30 xy\n","ERR");
    command("gain lock 2000 501 16\n","ERR");
    command("gain lock 2000 15 16\n","GAIN lock p100=2000 i100=15 d100=16");
    command("gain turn 160 5 18\n","GAIN turn p100=160 i100=5 d100=18");
    command("xy start\n","IMUXY xy=");
    command("xy read\n","IMUXY xy=");
    command("xy end\n","IMUXY xy=");
    assert(!drain(PORT_MOTOR));
    command("gain lock 140 16\n","GAIN lock");
    command("manual f 20 lock\n","");
    preflight(3,0);
    assert(!drain(PORT_MOTOR)); /* stale IMU */
    push_attitude(32512,0);
    command("manual l 30 lock\n","");
    preflight(3,0);
    assert(drain(PORT_MOTOR)==37 && bytes[8]==5 && bytes[16]==5);
    command("","");
    push_attitude(-32000,160);
    tick+=24; command("","");
    tick++; command("","");
    assert(drain(PORT_MOTOR)==37);
    assert(bytes[8]<bytes[24] && bytes[16]<bytes[32]);
    command("nav\n","NAV lock ok=1");
    command("keep\n","");
    tick+=151;
    command("","ERR NAV stale IMU");
    assert(strstr((char *)bytes, "TRAVEL lock dir=l rpm=30 peak=-1 delta=5625"));
    verify_stop();
}

static void check_travel(void)
{
    unsigned i;
    for (i=0;i<2;i++) {
        push_attitude(31744,0);
        command(i ? "manual f 30 lock\n" : "manual f 30 live\n","");
        preflight(3,0);
        assert(drain(PORT_MOTOR)==37);
        command("","");
        tick+=2;
        push_attitude(-31744,0); /* +11.25 deg, crosses +180 */
        command("","");
        tick+=1;
        push_attitude(-32768,0); /* +5.625 deg */
        command("","");
        command("stop\n", i ? "TRAVEL lock dir=f rpm=30 peak=11250 delta=5625" :
                               "TRAVEL free dir=f rpm=30 peak=11250 delta=5625");
        verify_stop();
    }
}

/* Open-loop manual remains usable without IMU. Never claim zero drift. */
static void check_unlocked_dropout(void)
{
    unsigned k;
    push_attitude(0,0);
    command("manual f 30 live\n","");
    preflight(3,0);
    assert(drain(PORT_MOTOR)==37);
    for (k = 0; k < 5U; ++k) {
        command("","");
        tick+=25;
        command("keep\n","");
        assert(drain(PORT_MOTOR)==37);
    }
    assert(bytes[8]==30);
    command("stop\n","TRAVEL free dir=f rpm=30 peak=-1");
    verify_stop();

    push_attitude(0,0);
    command("manual f 30 lock\n","");
    preflight(3,0);
    assert(drain(PORT_MOTOR)==37);
    command("stop\n","TRAVEL lock dir=f rpm=30 peak=-1");
    verify_stop();
}

static void check_turn(void)
{
    static const int yaw_samples[] = {16384,-32768,-16384,0,16384,-32768,-16384,0};
    unsigned i;
    command("turn ccw 0 20\n","ERR");
    command("turn cw 90 201\n","ERR");
    command("turn ccw 721 30\n","ERR");
    command("gain turn 160 18\n","GAIN turn");
    push_attitude(31744,0); /* 174.375 degrees */
    command("turn ccw 45 30\n","");
    preflight(3,0);
    assert(drain(PORT_MOTOR)==37 && bytes[5]==0xf6 && bytes[6]==1 && bytes[8]==5);
    command("","");
    for (i=1;i<=12;++i) {
        tick+=25;
        if (i==1) push_attitude(-30000,120);
        if (i>=3 && i%3==0) push_attitude(-25600,0);
        /* The sensor task consumes the IMU bytes before the next motion tick. */
        Attitude_Poll(tick);
        Bench_Poll();
        command(i%3==0 ? "keep\n" : "",i==11 ? "TURN done delta=45000 err=0" : "");
        if (i==11) break;
        if (i<3) assert(drain(PORT_MOTOR)==37);
        else assert(drain(PORT_MOTOR)==25 && bytes[5]==0xfe);
        command("","");
    }
    verify_stop();
    push_attitude(0,0);
    command("turn cw 90 25\n","");
    preflight(3,0);
    assert(drain(PORT_MOTOR)==37 && bytes[6]==0 && bytes[8]==5);
    command("","");
    push_attitude(2000,0);
    command("","ERR TURN wrong direction");
    verify_stop();

    push_attitude(0,0);
    command("turn ccw 720 25\n","");
    preflight(3,0);
    assert(drain(PORT_MOTOR)==37 && bytes[5]==0xf6 && bytes[6]==1);
    command("","");
    for (i=0;i<sizeof(yaw_samples)/sizeof(yaw_samples[0]);++i) {
        size_t transmitted;
        tick+=25;
        push_attitude(yaw_samples[i],0);
        Attitude_Poll(tick);
        Bench_Poll();
        command("keep\n","");
        if (i==3) {
            command("nav\n","delta=360000");
            assert(strstr((char *)bytes,"NAV turn"));
        }
        transmitted = drain(PORT_MOTOR);
        if (transmitted!=(i==7 ? 25U : 37U))
            fprintf(stderr,"720 degree turn sample %u transmitted %u bytes\n",i,(unsigned)transmitted);
        assert(transmitted==(i==7 ? 25U : 37U));
        command("","");
    }
    for (i=1;i<=8;++i) {
        tick+=25;
        push_attitude(0,0);
        Attitude_Poll(tick);
        Bench_Poll();
        command("keep\n",i==8 ? "TURN done delta=720000 err=0" : "");
        if (i!=8) {
            assert(drain(PORT_MOTOR)==25 && bytes[5]==0xfe);
            command("","");
        }
    }
    verify_stop();
}

static void stationary_sample(void)
{
    const uint8_t accel[11]={0x55,0x51,0,0,0,0,0,8,0,0,0xae}; /* +1 g */
    inject(PORT_IMU,accel,sizeof(accel));
    push_attitude(0,0);
    Attitude_Poll(tick);
}

static void check_manual_xy(void)
{
    unsigned i;
    assert(Attitude_Open(115200));
    for (i=0;i<=830;i++) {
        tick+=10;
        stationary_sample();
        if (i==80) command("xy start\n","IMUXY xy=live ms=0");
        if (i==180) command("xy read\n","IMUXY xy=live ms=1000 rawx=0 rawy=0");
    }
    command("xy read\n","IMUXY xy=ok ms=7500");
    assert(strstr((char*)bytes,"px=0 py=0"));
    command("xy start\n","IMUXY xy=live ms=0");
    command("xy end\n","IMUXY xy=ok");
    assert(!drain(PORT_MOTOR));
    puts("PASS independent IMU XY: 100 Hz, progress, auto finish, manual finish, no motor TX");
    command("locmove l 500 60 imu 0\n","ERR");
    command("locmanual l 60 typo 1\n","ERR");
    assert(!drain(PORT_MOTOR));
    command("locmove l 500 60 fuse 1\n","ERR");
    assert(!drain(PORT_MOTOR));
    command("locmove l 500 60 imu 1\n","");
    preflight_stream(4,0,stationary_sample);
    assert(drain(PORT_MOTOR)==37);
    command("nav\n","loc=imu lateral=1 wheel=0");
    tick+=26;
    command("","ERR LOC invalid");
    verify_stop();
    command("locmanual f 60 imu 1\n","ERR LOC");
    assert(!drain(PORT_MOTOR));
    puts("PASS XY command preflight, missing orientation, missing samples and stop");
}

static void check_position_modes(void)
{
    DriveSettings settings={.polarity={1,-1,1,-1},.lock=ROBOT_LOCK_GAINS,.strafe_scale=1.0f};
    DriveGoal g={.mode=DRIVE_MOVE,.direction=FORWARD,.rpm=60,.distance_mm=50,.lock=true,.line_xy=true};
    const int raw_x[]={50,20,-50,-20}, raw_y[]={20,-50,-20,50};
    const int along[]={0,50}, cross[]={0,20};
    const PositionMode modes[]={LOC_ENCODER,LOC_IMU,LOC_KALMAN};
    unsigned i, mount, k;
    DriveOutput out;
    DriveCycle c={.now=0};
    c.sample.has_angle=c.sample.has_gyro=true;
    c.complete_frame=c.emit=c.inertial_valid=true;
    assert(!Drive_SourceValid((PositionSource){(PositionMode)2,1}));
    for (i=0;i<sizeof(modes)/sizeof(modes[0]);++i) for (mount=1;mount<=4;mount++) {
        PositionMode mode=modes[i];
        g.source.mode=mode;
        g.source.mount=(uint8_t)mount;
        assert(Drive_Prepare(&g,&settings,&c.request));
        for (k=0;k<=9;k++) {
            c.start=!k;
            c.stopped_verified=k==9;
            c.sample.angle_ms=c.sample.gyro_ms=c.now=k*25;
            c.inertial_x=k ? raw_x[mount-1] : 0;
            c.inertial_y=k ? raw_y[mount-1] : 0;
            c.aligned.heading_valid=true;
            c.aligned.angle_ms=c.now;
            c.inertial_valid=mode!=LOC_KALMAN;
            Drive_Update(&c,&out);
            if (!k) { assert(out.status==DRIVE_OK); continue; }
            if (mode==LOC_KALMAN) {
                /* Without acceleration frames, four fixed encoders still locate at the origin. */
                assert(out.report.kf_frames==k);
                assert(out.report.delta_md==0 && out.report.cross_mm==0);
            } else assert(out.report.delta_md==along[mode] && out.report.cross_mm==cross[mode]);
            assert(out.report.wheel_delta_mm==0 && out.report.wheel_cross_mm==0);
            if (mode==LOC_IMU && k==9) assert(out.status==DRIVE_DONE);
            else {
                assert(out.status==DRIVE_OK);
                if (mode==LOC_IMU) assert(out.axes[0].mode==AX_STOP);
                else assert(out.axes[0].mode==AX_SPEED);
                if (mode==LOC_KALMAN) assert(out.report.trim_mrpm==0);
            }
        }
    }
    g.distance_mm=500;
    g.source.mode=LOC_IMU;
    g.source.mount=1;
    assert(Drive_Prepare(&g,&settings,&c.request));
    c.start=true;
    c.inertial_valid=true;
    c.inertial_x=50;
    c.inertial_y=-20;
    Drive_Update(&c,&out);
    assert(out.status==DRIVE_OK && out.report.trim_mrpm>0);
    c.inertial_x=100;
    Drive_Update(&c,&out);
    assert(out.status==DRIVE_XY_DISAGREE);
    c.inertial_valid=false;
    Drive_Update(&c,&out);
    assert(out.status==DRIVE_XY_INVALID);
    c.inertial_valid=true;
    c.start=c.emit=false;
    c.sample.angle_ms=c.sample.gyro_ms=c.now+=7500;
    Drive_Update(&c,&out);
    assert(out.status==DRIVE_XY_LIMIT);
    puts("PASS XY encoder / IMU / yaw Kalman: four mountings, cross trim, stop, timeout, drift and missing samples");
}

static void check_road_disturbance(void)
{
    DriveSettings settings={.polarity={1,-1,1,-1},.lock=ROBOT_LOCK_GAINS,.strafe_scale=1.10f,.fine=true};
    DriveGoal g={.rpm=60,.lock=true,.line_xy=true,.source={LOC_KALMAN,0}};
    for (int manual=0;manual<=1;++manual) for (int dir=FORWARD;dir<=RIGHT;++dir)
    for (int sign=-1;sign<=1;sign+=2) {
        DriveCycle c={.emit=true};
        DriveOutput out;
        g.direction=(DriveDirection)dir;
        g.mode=manual ? DRIVE_LOCK : DRIVE_MOVE;
        g.distance_mm=manual ? 0 : 300;
        assert(Drive_Prepare(&g,&settings,&c.request));
        assert(c.request.lock_heading && c.request.line_xy);
        c.sample.has_angle=c.sample.has_gyro=c.aligned.heading_valid=true;
        for (unsigned k=0;k<=10;++k) {
            c.start=!k;
            c.sample.angle_ms=c.sample.gyro_ms=c.aligned.angle_ms=c.now=k*25;
            c.complete_frame=k==2;
            /* Wheel drift perpendicular to travel, followed by a separate IMU yaw error. */
            for (unsigned w=0;w<4;++w) {
                int axis=dir>=LEFT ? 1 : (w==0 || w==3 ? -1 : 1);
                c.encoder_delta[w]=k==1 ? sign*axis*settings.polarity[w]*6000 : 0;
            }
            if (k>=3) c.sample.phase=c.sample.yaw=sign*2.0f;
            Drive_Update(&c,&out);
            assert(out.status==DRIVE_OK);
        }
        assert(out.report.kf_frames==1 && out.report.sampled_cross_mm*sign>3);
        assert(out.report.trim_mrpm*sign<0 && out.report.output_mrpm*sign<0);
    }
    puts("PASS Kalman disturbance: manual and distance, four directions, signed yaw and cross corrections");
}

static void check_line_xy(void)
{
    DriveSettings settings = {.polarity={1,-1,1,-1},.lock=ROBOT_LOCK_GAINS,.strafe_scale=1.10f};
    DriveGoal g = {.mode=DRIVE_MOVE,.rpm=60,.distance_mm=1000,.lock=true,.line_xy=true};
    int direction, drift;
    for (direction=-1; direction<=1; direction+=2) for (drift=-1; drift<=1; ++drift) {
        DriveCycle cycle = {.now=0};
        DriveOutput out;
        unsigned k,w;
        int32_t sum=0;
        g.direction = direction>0 ? LEFT : RIGHT;
        assert(Drive_Prepare(&g,&settings,&cycle.request));
        cycle.sample.has_angle=cycle.sample.has_gyro=true;
        cycle.emit=true;
        for (k=0;k<=16;++k) {
            cycle.start=k==0;
            cycle.sample.angle_ms=cycle.sample.gyro_ms=cycle.now=k*25;
            cycle.complete_frame=k==2;
            cycle.aligned.heading_valid=true;
            cycle.aligned.angle_ms=cycle.now;
            for (w=0;w<4;++w) {
                int side = w==0 || w==3 ? -direction : direction;
                cycle.encoder_delta[w]= k==1 ? settings.polarity[w]*(side*30000+drift*6000) : 0;
            }
            Drive_Update(&cycle,&out);
            assert(out.status==DRIVE_OK);
            if (k==1) assert(out.report.max_cross_mm==-1);
        }
        for (w=0;w<4;++w) sum+=settings.polarity[w]*out.axes[w].target;
        assert(out.report.along_mm*direction>90 && out.report.along_mm*direction<105);
        assert(drift ? (sum*drift<0 && out.report.trim_mrpm*drift<0) : sum==0);
        assert(abs(out.report.trim_mrpm)<=9000);
    }
    push_attitude(0,0);
    command("manual l 60 xy\n","");
    preflight(4,0);
    assert(drain(PORT_MOTOR)==37);
    command("nav\n","line=1");
    command("stop\n","");
    verify_stop();
    puts("PASS XY: lateral left/right, signed fore/aft correction, lock preflight, stop");
}

typedef enum { COAST, STUCK_RPM, LOST_FINAL_POSITION } StopScenario;
static void check_move(StopScenario scenario)
{
    unsigned i;
    bool settled = false;
    command("move ccw 100 30\n","ERR");
    command("move f 9 30\n","ERR");
    command("move f 5001 30\n","ERR");
    command("move f 100 4\n","ERR");
    command("scale 49\n","ERR");
    command("scale 151\n","ERR");
    command("scale 125\n","SCALE pct=125 next run");
    command("move l 100 60 live\n","");
    preflight(4,0);
    assert(drain(PORT_MOTOR)==37 && bytes[5]==0xf6 && bytes[8]==5);
    command("nav\n","NAV move");
    for (i=0;i<4U;++i) {
        uint8_t addr = (uint8_t)(i + 1U);
        uint8_t sign = (i < 2U) ? 1U : 0U; /* signs +-+-: FL-, FR-, RL+, RR+ for left */
        uint32_t mag = 34311U;             /* 125 mm / (pi*76) * 65536 */
        uint8_t reply[8] = {
            addr, 0x36U, sign,
            (uint8_t)(mag >> 24), (uint8_t)(mag >> 16), (uint8_t)(mag >> 8), (uint8_t)mag,
            0x6bU
        };
        command("","");
        tick+=5;
        command("","");
        assert(drain(PORT_MOTOR)==3 && bytes[0]==addr && bytes[1]==0x36U);
        tick++;
        inject(PORT_MOTOR, reply, sizeof(reply));
        command("","");
        tick+=19;
        command("keep\n","");
        if (i==3U) assert(drain(PORT_MOTOR)==25 && bytes[5]==0xfe);
        else assert(drain(PORT_MOTOR)==37 && bytes[5]==0xf6);
    }
    command("nav\n","goal=100 err=0 out=0 delta=100");
    /* 复现车停下时 1 号轮仍报 -11 RPM。不得跳过读回或提前成功。 */
    unsigned speeds=0, positions=0;
    for (i=0;i<1400U;++i) {
        size_t n;
        ++tick;
        command(i%100U ? "" : "keep\n","");
        if (strstr((char *)bytes,"ERR MOVE stop_verify_timeout")) {
            assert(speeds>=9);
            if (scenario==STUCK_RPM) assert(!positions && strstr((char *)bytes,"id=1 check=rpm"));
            else assert(scenario==LOST_FINAL_POSITION && positions && strstr((char *)bytes,"id=3 check=pos"));
            settled=true;
            break;
        }
        if (strstr((char *)bytes,"MOVE done goal=100 delta=100 err=0")) {
            assert(scenario==COAST);
            assert(strstr((char *)bytes,"xy=frames"));
            assert(speeds>=9 && positions==4);
            settled = true;
            break;
        }
        n=drain(PORT_MOTOR);
        if (!n) continue;
        if (n==25) { assert(bytes[5]==0xfe); continue; }
        assert(n==3);
        if (bytes[1]==0x35) {
            uint8_t rpm[]={bytes[0],0x35,0,0,0,0x6b};
            if (!speeds++ || scenario==STUCK_RPM) { rpm[2]=1; rpm[4]=11; }
            inject(PORT_MOTOR,rpm,sizeof(rpm));
        } else {
            uint8_t pos[]={bytes[0],0x36,bytes[0]<=2,0,0,0x86,0x07,0x6b};
            assert(bytes[1]==0x36 && speeds>=9);
            ++positions;
            if (scenario==LOST_FINAL_POSITION && bytes[0]==3) continue;
            inject(PORT_MOTOR,pos,sizeof(pos));
        }
    }
    assert(settled);
    verify_stop();
    command("scale 100\n","SCALE pct=100 next run");
}

static void check_probe(void)
{
    static const uint8_t accel[] = {0x55,0x51,0,0,0,0,0,8,0,0,0xae};
    static const uint8_t angle[] = {0x55,0x53,0,0,0,0,0,0,0,0,0xa8};
    static const uint8_t gyro[] = {0x55,0x52,0,0,0,0,0,0,0,0,0xa7};
    unsigned i;
    command("imu test\n","PROBE stale");
    for (i=0;i<=500;++i) {
        tick+=10;
        inject(PORT_IMU,angle,sizeof(angle));
        inject(PORT_IMU,gyro,sizeof(gyro));
        if (!i) command("imu test\n","PROBE running");
        else command("", i==500 ? "peak_mdps=0 angles=500 gyros=500 bad=0" : "");
    }
    command("imu\n","IMUSTAT ready=1");
    tick+=151;
    command("imu\n","IMUSTAT ready=0");
    for (i=0;i<=600;++i) {
        tick+=10;
        inject(PORT_IMU,accel,sizeof(accel));
        inject(PORT_IMU,gyro,sizeof(gyro));
        inject(PORT_IMU,angle,sizeof(angle));
        if (i==100) command("imu test\n","PROBE running");
        else command("",i==600 ? "xy=ok ix=0 iy=0 rawx=0 rawy=0" : "");
    }
    command("imu\n","accels=601 acc_ms=0 xy=ready");
    command("nav\n","xy=ready");
    tick+=151;
}

/* Drive the application through its two simulated serial links. The ARM
 * transaction can span many scheduler turns, so keep the whole debug log. */
static char arm_log[2048];

static void arm_tick(const char *line)
{
    ++tick;
    command(line,"");
    assert(strlen(arm_log)+strlen((char *)bytes)<sizeof(arm_log));
    strcat(arm_log,(char *)bytes);
}

static void arm_start(const char *line)
{
    tick+=10;
    arm_log[0]='\0';
    /* 单驱动器协议测试没有其它两轴，直接测试解析器和驱动服务。
     * 实车入口的无表保护在 check_arm_teaching 测，有表预检在 virtual_car 测。 */
    if (strstr(line," jog ") || strstr(line," run ") || strstr(line," goto ")) {
        ArmRequest req = {.action = ARM_READ};
        char buf[64], *words[5];
        assert(strlen(line)<sizeof(buf));
        strcpy(buf,line);
        words[0]=strtok(buf," \n");
        for (unsigned i=1;i<5;++i) {
            words[i]=strtok(NULL," \n");
            assert(words[i]);
        }
        assert(DebugArm_Parse(5,words,&req));
        assert(MotorBus_Arm(&req,tick+1));
        /* 同周期取消必须发生在第一次总线轮询之前。 */
        if (strstr(line,"\nstop\n")) MotorBus_Abort();
        arm_tick("");
    } else arm_tick(line);
}

static void arm_frame(uint8_t id, uint8_t code, size_t size)
{
    unsigned i;
    for (i=0; i<150; ++i) {
        size_t n=drain(PORT_MOTOR);
        if (n) {
            if (n!=size || bytes[0]!=id || bytes[1]!=code || bytes[n-1]!=0x6b)
                fprintf(stderr,"Expected %u/%02x, got %u/%02x (%u bytes), log %s\n",
                        id,code,bytes[0],bytes[1],(unsigned)n,arm_log);
            assert(n==size && bytes[0]==id && bytes[1]==code && bytes[n-1]==0x6b);
            return;
        }
        arm_tick("");
    }
    fprintf(stderr,"Missing motor %u/%02X, log: %s\n",id,code,arm_log);
    assert(0);
}

/* After a read, teach, completion or refusal there must be no further motion. */
static void arm_result(const char *text)
{
    unsigned i;
    for (i=0; i<150 && !strstr(arm_log,text); ++i) {
        assert(!drain(PORT_MOTOR));
        arm_tick("");
    }
    if (!strstr(arm_log,text)) {
        fprintf(stderr,"Expected '%s', log: %s\n",text,arm_log);
        assert(0);
    }
    assert(!drain(PORT_MOTOR));
}

static void arm_reply(const uint8_t *reply, size_t n)
{
    inject(PORT_MOTOR,reply,n);
    arm_tick("");
}

static void arm_config(uint8_t id, uint8_t microsteps, uint8_t response, uint8_t pulse_mode)
{
    const uint8_t opt[]={id,0x1a,6,0x6b};
    uint8_t cfg[sizeof(emm_config)];
    memcpy(cfg,emm_config,sizeof(cfg));
    cfg[0]=cfg[20]=id;
    cfg[5]=pulse_mode;
    cfg[9]=microsteps;
    cfg[22]=response;
    arm_frame(id,0x1a,3);
    arm_reply(opt,sizeof(opt));
    arm_frame(id,0x42,4);
    assert(bytes[2]==0x6c);
    arm_reply(cfg,sizeof(cfg));
}

static void arm_measure(uint8_t id, int32_t position, uint8_t speed)
{
    uint32_t mag=position<0 ? 0U-(uint32_t)position : (uint32_t)position;
    const uint8_t rpm[]={id,0x35,0,0,speed,0x6b};
    const uint8_t pos[]={id,0x36,position<0,(uint8_t)(mag>>24),(uint8_t)(mag>>16),
                         (uint8_t)(mag>>8),(uint8_t)mag,0x6b};
    arm_frame(id,0x35,3);
    arm_reply(rpm,sizeof(rpm));
    arm_frame(id,0x36,3);
    arm_reply(pos,sizeof(pos));
}

static void arm_sample(uint8_t id, int32_t position, uint8_t speed)
{
    const uint8_t flags[]={id,0x3c,3,speed?1:3,0x6b};
    arm_frame(id,0x3c,3);
    arm_reply(flags,sizeof(flags));
    arm_measure(id,position,speed);
}

static void arm_preflight(const char *line, uint8_t id, int32_t position)
{
    arm_start(line);
    arm_config(id,16,1,2);
    arm_sample(id,position,0);
}

static void arm_position(uint8_t id, int pulses, unsigned rpm)
{
    unsigned mag=(unsigned)(pulses<0 ? -pulses : pulses);
    arm_frame(id,0xfd,13);
    assert(bytes[2]==(pulses<0) && bytes[3]==0 && bytes[4]==rpm && bytes[5]);
    assert(!bytes[6] && !bytes[7] && bytes[8]==mag/256U && bytes[9]==mag%256U);
    assert(bytes[10]==2 && bytes[11]==0); /* current position, no deferred action */
}

static void arm_ack(uint8_t id, uint8_t status)
{
    const uint8_t ack[]={id,0xfd,status,0x6b};
    arm_reply(ack,sizeof(ack));
}

static void arm_arrive(uint8_t id, int32_t position)
{
    arm_ack(id,2);
    assert(!strstr(arm_log,"state=done"));
    arm_sample(id,position,0);
    assert(!strstr(arm_log,"state=done"));
    arm_tick("keep\n");
    arm_sample(id,position,0);
    arm_result("state=done");
    assert(!strstr(arm_log,"ERR"));
}

static void arm_stopped_check(uint8_t active, bool expect_done)
{
    unsigned i;
    if (active) {
        arm_frame(active,0xfe,5);
        assert(bytes[2]==0x98 && !bytes[3]);
    }
    for (i=1; i<=7; ++i) {
        if (i==active) continue;
        arm_frame((uint8_t)i,0xfe,5);
        assert(bytes[2]==0x98 && !bytes[3]);
    }
    arm_result("STOP frames");
    assert(expect_done ? strstr(arm_log,"state=done") != NULL : !strstr(arm_log,"state=done"));
}

static void arm_stopped(uint8_t active)
{
    arm_stopped_check(active, false);
}

/* Use synthetic motor data for the 0.9-degree variant and long moves.
 * The UI must not be the only place that bounds a taught return. */
static void check_arm_limits(void)
{
    ArmTeaching teaching = {0};
    ArmRequest request = {.action = ARM_ZERO, .id = 6};
    ArmSample sample = {.position = -500, .flags = 0x0303, .microsteps = 16,
                        .ppr = 6400, .response = 1, .pulse_mode = 2, .options = 7};
    ArmMove move;
    bool done;
    assert(Arm_Prepare(&request,&sample,&teaching,&move)==ARM_OK);
    request.action = ARM_JOG;
    request.pulses = 32;
    request.rpm = 10;
    assert(Arm_Prepare(&request,&sample,&teaching,&move)==ARM_OK);
    assert(move.target==-172 && move.pulses==32);
    assert(Arm_Observe(&move,&sample,799,&done)==ARM_OK && !done);
    assert(Arm_Observe(&move,&sample,800,&done)==ARM_STALLED && !done);
    assert(Arm_Observe(&move,&sample,move.timeout_ms,&done)==ARM_TIMEOUT && !done);
    request.action = ARM_GOTO;
    sample.flags=0x0301;
    assert(Arm_Prepare(&request,&sample,&teaching,&move)==ARM_MOVING);
    sample.flags=0x0303;
    sample.position=teaching.last=teaching.point[0]+65536;
    request.rpm=5;
    assert(Arm_Prepare(&request,&sample,&teaching,&move)==ARM_SPEED);
    request.rpm=30;
    assert(Arm_Prepare(&request,&sample,&teaching,&move)==ARM_OK);
    assert(move.pulses==-6400 && move.target==-500);
    sample.position=teaching.last=teaching.point[0]+3*65536;
    assert(Arm_Prepare(&request,&sample,&teaching,&move)==ARM_RANGE);
    sample.options=6;
    assert(Arm_Prepare(&request,&sample,&teaching,&move)==ARM_CHANGED && !teaching.valid);
}

/* 3200 pulses/rev, 65536 encoder units/rev. Teach on both sides of zero
 * and cross the sign boundary without writing the driver's own origin. */
static void check_arm_teaching(void)
{
    command("arm 5 run + 10\n","reason=profile");
    command("arm 5 goto 0 10\n","reason=profile");
    command("arm 5 target +20 10\n","reason=profile");
    command("arm 5 jog +33 5\n","reason=profile");
    assert(MotorBus_Idle() && !drain(PORT_MOTOR));
    arm_log[0]=0;
    arm_tick("arm 5 jog +32 30\n");
    arm_config(5,16,1,2);
    arm_sample(5,-975,0);
    arm_position(5,32,5);
    arm_arrive(5,-320);
    arm_preflight("arm 5 read\n",5,-320);
    arm_result("ARM id=5 state=read");
    assert(strstr(arm_log,"pos=-320") && strstr(arm_log,"ppr=3200"));
    assert(strstr(arm_log,"response=1") && strstr(arm_log,"options=6"));
    arm_preflight("arm 5 zero\n",5,-320);
    arm_result("ARM id=5 state=zero");
    assert(strstr(arm_log,"rel=0"));
    arm_preflight("arm 5 goto a 10\n",5,-320);
    arm_result("reason=unmarked");
    arm_preflight("arm 5 jog +32 10\n",5,-320);
    arm_position(5,32,10);
    command("wheels\n","ERR"); /* no competing transaction on USART3 */
    arm_arrive(5,335);
    arm_preflight("arm 5 mark a\n",5,335);
    arm_result("state=mark");
    assert(strstr(arm_log,"a=32"));
    arm_preflight("arm 5 jog -64 10\n",5,335);
    arm_position(5,-64,10);
    arm_arrive(5,-975);
    arm_preflight("arm 5 mark b\n",5,-975);
    arm_result("state=mark");
    assert(strstr(arm_log,"b=-32"));
    arm_preflight("arm 5 jog -1 10\n",5,-975);
    arm_result("reason=range"); /* would cross the taught window */
    arm_preflight("arm 6 read\n",6,123);
    arm_result("ARM id=6 state=read");
    assert(strstr(arm_log,"rel=NA") && strstr(arm_log,"a=NA"));
    arm_preflight("arm 5 goto a 10\n",5,-975);
    arm_position(5,64,10);
    arm_arrive(5,335);
    arm_preflight("arm 5 goto b 10\n",5,335);
    arm_position(5,-64,10);
    arm_arrive(5,-975);
    arm_preflight("arm 5 goto 0 10\n",5,-975);
    arm_position(5,32,10);
    arm_arrive(5,-320);
    arm_preflight("arm 5 goto 0 10\n",5,-320);
    assert(!strstr(arm_log,"state=done"));
    arm_sample(5,-320,0); /* already there, no FD */
    arm_result("state=done");
    arm_preflight("arm 5 goto b 10\n",5,9000); /* unexplained displacement */
    arm_result("reason=changed");
    arm_preflight("arm 5 zero\n",5,9000);
    arm_result("state=zero");
    arm_start("arm 5 clear\n");
    arm_result("ARM id=5 state=clear");
    arm_preflight("arm 5 goto a 10\n",5,9000);
    arm_result("reason=unreferenced");
}

static void check_arm_faults(void)
{
    const uint8_t x_mode[]={6,0x1a,4,0x6b};
    const uint8_t blocked[]={6,0x3c,3,0x0d,0x6b};
    uint32_t started;
    command("arm 4 jog +32 10\n","ERR");
    command("arm 8 read\n","ERR");
    command("arm 6 jog +0 10\n","ERR");
    command("arm 6 jog -257 10\n","ERR");
    command("arm 6 jog +32 4\n","ERR");
    command("arm 6 jog +32 31\n","ERR");
    command("arm 6 jog +32 10 extra\n","ERR");
    assert(!drain(PORT_MOTOR));
    arm_start("arm 6 jog +32 10\n");
    arm_frame(6,0x1a,3);
    arm_result("reason=offline"); /* offline during preflight */
    arm_start("arm 6 jog +32 10\n");
    arm_frame(6,0x1a,3);
    arm_reply(x_mode,sizeof(x_mode));
    arm_result("reason=mode");
    arm_start("arm 6 jog +32 10\n");
    arm_config(6,8,1,2);
    arm_sample(6,0,0);
    arm_result("reason=config");
    arm_start("arm 6 jog +32 10\n");
    arm_config(6,16,0,2);
    arm_sample(6,0,0);
    arm_result("reason=response");
    arm_start("arm 6 jog +32 10\n");
    arm_config(6,16,1,4); /* limit inputs enabled, both pins low */
    arm_sample(6,0,0);
    arm_result("reason=limit");
    arm_start("arm 6 jog +32 10\n");
    arm_config(6,16,1,2);
    arm_frame(6,0x3c,3);
    arm_reply(blocked,sizeof(blocked));
    arm_measure(6,0,0);
    arm_result("reason=fault");
    arm_preflight("arm 6 jog +32 10\n",6,INT32_MAX-16);
    arm_result("reason=range");

    /* 经真实串口入口同一轮提交与取消，第一帧必须就是停车。 */
    arm_log[0]=0;
    arm_tick("arm 5 jog +32 10\nstop\n");
    arm_stopped(0);
    arm_preflight("arm 6 jog -32 10\n",6,0);
    arm_position(6,-32,10);
    arm_ack(6,0xe2);
    arm_stopped(6);
    assert(strstr(arm_log,"reason=ack"));
    arm_preflight("arm 7 jog +32 10\n",7,0);
    arm_position(7,32,10);
    arm_stopped(7); /* no ACK, no automatic resend */
    assert(strstr(arm_log,"reason=ack"));
    arm_preflight("arm 7 jog +256 5\n",7,0);
    arm_position(7,256,5);
    arm_ack(7,2);
    started=tick;
    while (tick-started<320U) {
        arm_tick("keep\n");
        arm_sample(7,(int32_t)(5U*(tick-started)),5);
    }
    assert(strstr(arm_log,"state=moving") && !strstr(arm_log,"state=done"));
    tick+=300;
    arm_tick("");
    arm_stopped(7);
    assert(strstr(arm_log,"reason=lease"));
    arm_preflight("arm 6 jog +32 10\n",6,0);
    arm_position(6,32,10);
    arm_ack(6,2);
    arm_sample(6,0,0);
    arm_sample(6,0,0); /* stale reached flag while position is unchanged */
    assert(!strstr(arm_log,"state=done"));
    arm_tick("stop\n");
    arm_stopped(6);
    assert(strstr(arm_log,"reason=canceled"));
    arm_preflight("arm 6 jog +32 10\n",6,0);
    arm_position(6,32,10);
    arm_ack(6,2);
    arm_frame(6,0x3c,3);
    arm_reply(blocked,sizeof(blocked));
    arm_stopped(6);
    assert(strstr(arm_log,"reason=fault"));
    arm_preflight("arm 7 jog +32 10\n",7,0);
    arm_position(7,32,10);
    arm_ack(7,2);
    arm_sample(7,-300,0);
    arm_stopped(7);
    assert(strstr(arm_log,"reason=reversed"));
    assert(!TIM3->CR1 && !TIM4->CR1);
    tick+=10;
}

static void arm_speed(uint8_t id, bool ccw, unsigned rpm)
{
    ZdtFrame f;
    arm_frame(id,0xf6,8);
    assert(zdt_pack_emm_speed(&f,id,ccw,(uint16_t)rpm,ARM_ACCEL));
    assert(!memcmp(bytes,f.data,8));
}

static void arm_speed_ack(uint8_t id, uint8_t status)
{
    const uint8_t ack[] = {id,0xf6,status,0x6b};
    arm_reply(ack,sizeof(ack));
}

static void check_arm_run(void)
{
    uint32_t started;
    command("arm 6 run ++ 10\n","ERR");
    command("arm 6 run + 4\n","ERR");
    command("arm 6 run + 31\n","ERR");
    command("arm 6 run x 10\n","ERR");
    command("arm 6 run + 10 extra\n","ERR");

    /* Run before zeroing, then stop cleanly without ERR. */
    arm_preflight("arm 6 run + 10\n",6,0);
    arm_speed(6,false,10);
    arm_speed_ack(6,2);
    arm_result("state=moving");
    arm_sample(6,500,10);
    arm_tick("stop\n");
    arm_stopped_check(6,true);
    assert(strstr(arm_log,"state=done") && !strstr(arm_log,"ERR"));

    /* Zero at settled position (>512 counts past last sample). */
    arm_preflight("arm 6 zero\n",6,1500);
    arm_result("state=zero");
    assert(strstr(arm_log,"rel=0"));

    /* Run negative after zero, keep reference across stop and coasting read. */
    arm_preflight("arm 6 run - 12\n",6,1500);
    arm_speed(6,true,12);
    arm_speed_ack(6,2);
    arm_sample(6,500,12);
    arm_tick("stop\n");
    arm_stopped_check(6,true);
    assert(strstr(arm_log,"state=done") && !strstr(arm_log,"ERR"));
    arm_preflight("arm 6 read\n",6,-600);
    arm_result("state=read");
    assert(!strstr(arm_log,"ERR") && !strstr(arm_log,"rel=NA"));

    /* Mark A and B, then confirm run still works when valid==7 and preserves marks. */
    arm_preflight("arm 6 mark a\n",6,-600);
    arm_result("state=mark");
    assert(strstr(arm_log,"a=-103"));
    arm_preflight("arm 6 mark b\n",6,-600);
    arm_result("state=mark");
    arm_preflight("arm 6 run + 10\n",6,-600);
    arm_speed(6,false,10);
    arm_speed_ack(6,2);
    started = tick;
    while (tick - started < 200U) {
        arm_tick("keep\n");
        arm_sample(6,2000,10);
    }
    arm_tick("stop\n");
    arm_stopped_check(6,true);
    assert(strstr(arm_log,"state=done") && !strstr(arm_log,"ERR"));
    arm_preflight("arm 6 read\n",6,2500);
    arm_result("state=read");
    assert(strstr(arm_log,"a=-103") && !strstr(arm_log,"ERR"));

    /* Lease timeout still stops ARM_RUN with reason=lease. */
    arm_preflight("arm 6 run + 10\n",6,2500);
    arm_speed(6,false,10);
    arm_speed_ack(6,2);
    tick += MANUAL_LEASE_MS + 10U;
    arm_tick("");
    arm_stopped(6);
    assert(strstr(arm_log,"reason=lease"));

    /* Quick cancel during preflight keeps existing reference intact. */
    arm_preflight("arm 6 zero\n",6,2500);
    arm_result("state=zero");
    arm_start("arm 6 run + 10\nstop\n");
    arm_stopped(0);
    arm_preflight("arm 6 read\n",6,2500);
    arm_result("state=read");
    assert(strstr(arm_log,"rel=0"));
    tick += 10;
}

/* No TC interrupt/progress. A stalled link must stay inhibited even if it
 * recovers after the deadline and is able to transmit the four stops. */
static void check_tx_stall(void)
{
    command("wheels\n","");
    assert(USART3->CR1 & USART_CR1_TXEIE);
    tick+=26;
    command("","TX stalled");
    assert(drain(PORT_MOTOR)==3 && bytes[1]==0x1a);
    verify_stop();
    command("drive f 5\n","TX fault latched");
    assert(!drain(PORT_MOTOR));
}

static void check_tx_queue(void)
{
    uint8_t buf[1023];
    size_t i;
    for (i=0; i<sizeof(buf); i++) buf[i]=(uint8_t)i;
    assert(Serial_Write(PORT_DEBUG,buf,sizeof(buf)));
    assert(!Serial_Write(PORT_DEBUG,buf,2));
    assert(drain(PORT_DEBUG)==sizeof(buf) && !memcmp(bytes,buf,sizeof(buf)));
    assert(Serial_Stats(PORT_DEBUG).tx_rejected == 1U);
    assert(!Serial_Write(PORT_IMU,buf,1));
    assert(!Serial_Write(PORT_QR,buf,1));
}

static void check_bounded_arm(void)
{
    ArmSample sample = {.position=-500, .flags=0x0303, .microsteps=16,
                        .ppr=3200, .response=1, .pulse_mode=2, .options=6};
    ArmRequest req = {.action=ARM_RUN, .id=5, .pulses=1, .rpm=10,
                      .expected_ppr=3200, .lower=-1000, .upper=1000, .guard_ms=300};
    ArmTeaching t = {0};
    ArmMove m;
    bool done;
    assert(Arm_Prepare(&req,&sample,&t,&m) == ARM_UNREFERENCED);
    req.action = ARM_ZERO;
    assert(Arm_Prepare(&req,&sample,&t,&m) == ARM_OK);
    req.action = ARM_RUN;
    sample.pulse_mode = 4;
    sample.flags = 0x0313; /* 一个硬限位输入有效，编码器与驱动器仍健康。 */
    assert(Arm_Prepare(&req,&sample,&t,&m) == ARM_LIMIT);
    assert(t.valid == 1U && t.point[0] == -500);
    sample.flags = 0x0333;
    {
        RaceConfig road;
        RaceConfig_Default(&road);
        road.road_mode=1;
        ArmRequest long_move=req;
        long_move.action=ARM_TARGET;
        long_move.manual=&road;
        long_move.upper=long_move.target=32000;
        long_move.rpm=5;
        assert(Arm_Prepare(&long_move,&sample,&t,&m)==ARM_OK && m.timeout_ms>120000U);
        long_move.rpm=(uint16_t)(road.axis[0].rpm+1);
        assert(!Arm_Valid(&long_move));
        ArmRequest pick=long_move;
        ArmSample stopped=sample;
        road.axis[0].rpm=80;
        road.axis[1].rpm=120;
        road.axis[2].rpm=110;
        pick.id=6;
        pick.rpm=120;
        pick.lower=-12000;
        pick.target=-4353;
        assert(Arm_Prepare(&pick,&sample,&t,&m)==ARM_OK && m.emm_accel==216U);
        assert(m.timeout_ms==680U+240U+ARM_SETTLE_MS);
        stopped.position=m.commanded;
        ArmTeaching lowered=t;
        lowered.last=stopped.position;
        pick.target=0;
        assert(Arm_Prepare(&pick,&stopped,&lowered,&m)==ARM_OK && m.emm_accel==216U && m.pulses==4353);
        road.safe_lift=0;
        road.axis_tol[1]=1;
        stopped.position=sample.position-16;
        assert(Arm_Prepare(&pick,&stopped,&t,&m)==ARM_OK && !m.pulses);
        stopped.position=sample.position-43;
        assert(Arm_Prepare(&pick,&stopped,&t,&m)==ARM_OK && m.pulses==2);
        road.axis[1].rpm=pick.rpm=300;
        pick.target=-4500;
        assert(Arm_Prepare(&pick,&sample,&t,&m)==ARM_OK && m.timeout_ms==281U+600U+ARM_SETTLE_MS);
        road.emm_accel[5]=230;
        assert(Arm_Prepare(&pick,&sample,&t,&m)==ARM_OK && m.emm_accel==230U &&
               m.timeout_ms==281U+390U+ARM_SETTLE_MS);
        road.emm_accel[5]=0;
        assert(Arm_Prepare(&pick,&sample,&t,&m)==ARM_OK && !m.emm_accel &&
               m.timeout_ms==281U+ARM_SETTLE_MS);
        road.emm_accel[5]=100;
        pick.fold_target=true;
        pick.target=-4353;
        assert(Arm_Prepare(&pick,&sample,&t,&m)==ARM_OK && m.emm_accel==ARM_ACCEL);
        pick.fold_target=false;
        pick.id=5;
        pick.rpm=80;
        assert(Arm_Prepare(&pick,&sample,&t,&m)==ARM_OK && m.emm_accel==145U);
        pick.id=7;
        pick.rpm=110;
        pick.target=3600;
        assert(Arm_Prepare(&pick,&sample,&t,&m)==ARM_OK && m.emm_accel==216U);
        assert(m.timeout_ms==613U+220U+ARM_SETTLE_MS);
        /* Near the old deadline, a stopped sample alone still cannot finish. */
        /* 150 counts at 3200 PPR rounds to 7 pulses in ARM rel. */
        ArmMove boundary=m;
        stopped.position=m.target+150;
        assert(Arm_Observe(&boundary,&stopped,2000,&done)==ARM_OK && !done);
        assert(Arm_Observe(&boundary,&stopped,2050,&done)==ARM_OK && done);
        stopped.position=m.commanded+123;
        stopped.rpm=1;
        assert(Arm_Observe(&m,&stopped,2100,&done)==ARM_OK && !done);
        stopped.rpm=0;
        assert(Arm_Observe(&m,&stopped,2172,&done)==ARM_OK && !done);
        ArmMove late=m;
        assert(Arm_Observe(&late,&stopped,late.timeout_ms,&done)==ARM_TIMEOUT && !done);
        assert(Arm_Observe(&m,&stopped,2220,&done)==ARM_OK && done);
        /* 17:07:28，目标 4064，4053 时仍未收到驱动器到位位。 */
        pick.target=4064;
        road.axis_tol[2]=15;
        assert(Arm_Prepare(&pick,&sample,&t,&m)==ARM_OK);
        uint32_t base=m.timeout_ms;
        stopped.position=m.commanded-18*20;
        stopped.flags &= ~2U;
        assert(Arm_Observe(&m,&stopped,base-200,&done)==ARM_OK && !done);
        assert(m.timeout_ms==base+4000U);
        stopped.position=m.commanded-11*20;
        assert(Arm_Observe(&m,&stopped,base+100,&done)==ARM_OK && !done);
        ArmMove stuck=m;
        assert(Arm_Observe(&stuck,&stopped,base+900,&done)==ARM_STALLED && !done);
        stopped.flags |= 2U;
        assert(Arm_Observe(&m,&stopped,base+200,&done)==ARM_OK && !done);
        assert(Arm_Observe(&m,&stopped,base+260,&done)==ARM_OK && done && m.timeout_ms==base+4000U);
        pick.id=5;pick.rpm=80;pick.target=4993;
        stopped.position=sample.position+102216;
        lowered.last=stopped.position;
        assert(Arm_Prepare(&pick,&stopped,&lowered,&m)==ARM_OK && !m.pulses);
        road.axis_tol[0]=1;
        assert(Arm_Prepare(&pick,&stopped,&lowered,&m)==ARM_OK && m.pulses>0);
        assert(m.trim && m.emm_accel==100 && m.pulses==2);
        stopped.rpm=1;
        assert(Arm_Prepare(&pick,&stopped,&lowered,&m)==ARM_MOVING);
        pick.id=7;pick.target=4064;
        road.trim_accel[2]=83;
        assert(Arm_Prepare(&pick,&sample,&t,&m)==ARM_OK && !m.trim);
        stopped.position=m.target-400;
        stopped.rpm=0;
        stopped.flags &= ~2U;
        assert(!Arm_TrimReady(&pick,&m,&stopped,&t));
        stopped.flags |= 2U;
        assert(Arm_TrimReady(&pick,&m,&stopped,&t));
        lowered.last=stopped.position;
        assert(Arm_Prepare(&pick,&stopped,&lowered,&m)==ARM_OK && m.trim && m.emm_accel==83);
        assert(!Arm_TrimReady(&pick,&m,&stopped,&lowered));
        road.trim_span[2]=0;
        assert(Arm_Prepare(&pick,&stopped,&lowered,&m)==ARM_OK && !m.trim && m.emm_accel==216);
    }
    assert(Arm_Prepare(&req,&sample,&t,&m) == ARM_OK);
    sample.pulse_mode = 2;
    sample.flags = 0x0303;
    {
        ArmTeaching after_stop = t;
        ArmSample stopped = sample;
        const ArmRequest read = {.action = ARM_READ};
        Arm_ExpectStoppedReference(&after_stop, stopped.position, stopped.position);
        stopped.position += 120;
        assert(Arm_Prepare(&read,&stopped,&after_stop,&m) == ARM_OK);
        assert(after_stop.valid == 1U && after_stop.point[0] == t.point[0]);
        assert(after_stop.last == stopped.position && !after_stop.settle);
        Arm_ExpectStoppedReference(&after_stop, stopped.position, stopped.position);
        stopped.position += 600; /* 停车后读到异常坐标跳变。 */
        assert(Arm_Prepare(&read,&stopped,&after_stop,&m) == ARM_OK);
        assert(!after_stop.valid);
    }
    req.expected_ppr = 6400;
    assert(Arm_Prepare(&req,&sample,&t,&m) == ARM_CONFIG);
    req.expected_ppr = 3200;
    assert(Arm_Prepare(&req,&sample,&t,&m) == ARM_OK);
    assert(m.bounded && m.upper == 19980 && m.lower == -20980);
    sample.position = m.upper - 4000;
    assert(Arm_CheckRun(&req,&m,&sample) == ARM_OK);
    sample.rpm = 18;
    assert(Arm_CheckRun(&req,&m,&sample) == ARM_BRAKE);
    req.pulses = -1;
    assert(Arm_CheckRun(&req,&m,&sample) == ARM_OK);
    sample.position = m.lower + 200;
    assert(Arm_CheckRun(&req,&m,&sample) == ARM_BRAKE);
    sample.position = m.lower - 1;
    assert(Arm_CheckRun(&req,&m,&sample) == ARM_LIMIT);
    sample.rpm = 0;
    sample.position = t.last = m.upper - 10;
    req.action = ARM_JOG;
    req.pulses = 8;
    assert(Arm_Prepare(&req,&sample,&t,&m) == ARM_LIMIT);
    req.pulses = -8;
    assert(Arm_Prepare(&req,&sample,&t,&m) == ARM_OK);
    sample.position = m.upper + 1;
    assert(Arm_Observe(&m,&sample,10,&done) == ARM_LIMIT && !done);

    /* 已设软限位时容许瞬时越过约 26 脉冲，连续到位前不可结束本步。 */
    {
        ArmMove move = {.origin=0, .target=80000, .commanded=80000, .pulses=3906,
                        .timeout_ms=4000, .best=80000, .bounded=true, .lower=-1000, .upper=90000};
        ArmSample feedback = sample;
        feedback.position = 80533;
        feedback.rpm = 2;
        assert(Arm_Observe(&move,&feedback,1000,&done) == ARM_OK && !done);
        ArmMove not_settled = move;
        feedback.rpm = 0;
        assert(Arm_Observe(&not_settled,&feedback,1800,&done) == ARM_OVERSHOOT && !done);
        feedback.position = 80010;
        assert(Arm_Observe(&move,&feedback,1060,&done) == ARM_OK && !done);
        assert(Arm_Observe(&move,&feedback,1120,&done) == ARM_OK && done);
    }

    /* 7 号轴现场复现：参考点与下限重合，直接四舍五入会多走一点。 */
    sample.position = -34975;
    req.id = 7;
    req.action = ARM_ZERO;
    req.lower = 0;
    req.upper = 3298;
    assert(Arm_Prepare(&req,&sample,&t,&m) == ARM_OK);
    sample.position = t.last = 32559;
    req.action = ARM_GOTO;
    req.point = 0;
    assert(Arm_Prepare(&req,&sample,&t,&m) == ARM_OK);
    assert(m.lower == -34975 && m.upper == 32568 && m.target == m.lower);
    assert(m.pulses == -3297); /* -3298 会让编码器预测位置落到下限之外 */
    sample.position = m.lower + 11;
    assert(Arm_Observe(&m,&sample,6185,&done) == ARM_OK && !done);
    assert(Arm_Observe(&m,&sample,6225,&done) == ARM_OK && done);
    sample.position = m.lower - 1;
    assert(Arm_Observe(&m,&sample,6265,&done) == ARM_LIMIT && !done);

    /* 上限为参考点时也向内取整。确实越界的起点依旧拦截。 */
    sample.position = 34975;
    req.action = ARM_ZERO;
    req.lower = -3298;
    req.upper = 0;
    assert(Arm_Prepare(&req,&sample,&t,&m) == ARM_OK);
    sample.position = t.last = -32559;
    req.action = ARM_GOTO;
    assert(Arm_Prepare(&req,&sample,&t,&m) == ARM_OK);
    assert(m.target == m.upper && m.pulses == 3297);
    sample.position = t.last = m.lower - 1;
    assert(Arm_Prepare(&req,&sample,&t,&m) == ARM_RANGE);
    /* 短距 1 脉冲量化回归：距目标 11 计数发 1 脉冲（+20 计数）落点 +20，不得报 ARM_STALLED。 */
    sample.position = t.last = 0;
    req.action = ARM_ZERO;
    req.lower = -1000;
    req.upper = 1000;
    assert(Arm_Prepare(&req,&sample,&t,&m) == ARM_OK);
    sample.position = t.last = -11;
    req.action = ARM_TARGET;
    req.target = 0;
    assert(Arm_Prepare(&req,&sample,&t,&m) == ARM_OK && m.pulses == 1);
    sample.position = 9;
    assert(Arm_Observe(&m,&sample,40,&done) == ARM_OK && !done);
    assert(Arm_Observe(&m,&sample,80,&done) == ARM_OK && done);
    puts("PASS arm reference at soft limits: inward pulse rounding, limits still enforced");
    puts("PASS manual arm limits: origin, pulse scale, speed guard, both directions, overshoot");
}

/* 在整车联测中按 8N1 的字节数延迟应答。虚拟时钟按毫秒向上取整，
 * 不改变寄存器用例，也不把线速当作机械响应时间。 */
static bool wire_delay;
static struct {
    uint8_t data[96];
    size_t length, tx_length;
    uint32_t due;
} wire[PORT_COUNT];

static void peripheral_reply(Port port, size_t tx_len, const void *data, size_t n)
{
    uint32_t baud = Serial_Stats(port).baud;
    if (!wire_delay) { inject(port,data,n); return; }
    assert(baud && n + wire[port].length <= sizeof(wire[port].data));
    if (!wire[port].length) wire[port].tx_length = tx_len;
    memcpy(wire[port].data + wire[port].length, data, n);
    wire[port].length += n;
    wire[port].due = tick + (uint32_t)
        (((wire[port].tx_length + wire[port].length) * 10000U + baud-1) / baud);
}

static void receive_due(Port port)
{
    if (wire[port].length && tick >= wire[port].due) {
        inject(port,wire[port].data,wire[port].length);
        wire[port].length = 0;
    }
}

#include "virtual_screen.inc"
#include "virtual_car.inc"
#include "virtual_pi_diag.inc"
#include "virtual_boot.inc"
#include "virtual_fp.inc"

int main(void)
{
    check_mission();
    check_boot();
    check_console_and_qr();
    check_motor();
    check_emm();
    check_drive();
    check_manual();
    check_manual_telemetry();
    check_sensors();
    check_probe();
    check_heading_lock();
    check_travel();
    check_unlocked_dropout();
    check_turn();
    check_move(COAST);
    check_move(STUCK_RPM);
    check_move(LOST_FINAL_POSITION);
    check_line_xy();
    check_road_disturbance();
    check_position_modes();
    check_manual_xy();
    check_spin();
    check_control_timeout();
    check_lease_boundary();
    check_arm_limits();
    check_arm_teaching();
    check_arm_faults();
    check_arm_run();
    check_bounded_arm();
    check_screen();
    check_pi_diag();
    check_automatic();
    check_offline_chassis();
    check_long_bench_strafe();
    check_boot_modes();
    check_fp_vehicle();
    check_fp_drive_only();
    check_tx_queue();
    check_tx_stall();
    puts("Bench integration passed (mock registers, real IRQs and command handlers)");
    return 0;
}
