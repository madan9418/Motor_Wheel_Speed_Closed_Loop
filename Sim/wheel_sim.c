/* Desktop experiment: deliberately simple first-order wheel, no measured motor data. */
#include <stdio.h>
#include <math.h>
#include "../User/wheel_control.h"

static void run_case(int closed_loop)
{
    const unsigned step_ms = 10;
    const float target = 90.0f;
    const float full_scale_rpm = 300.0f;
    const float time_constant_s = 0.20f;
    float speed = 0, revolutions = 0, filtered = 0, integral = 0;
    uint16_t previous = 0;
    for (unsigned ms = 0; ms <= 12000; ms += step_ms) {
        uint16_t angle = (uint16_t)((unsigned)(revolutions * 16384.0f) % 16384u);
        float measured = wheel_rpm(wheel_delta(angle, previous), step_ms);
        filtered += 0.25f * (measured - filtered);
        previous = angle;
        unsigned duty = closed_loop ? wheel_pi(target - filtered, step_ms, &integral) : 300u;
        float load = ms >= 6000 ? 20.0f : 0.0f;
        printf("%u,%s,%.1f,%.3f,%u,%.1f\n", ms, closed_loop ? "PI" : "PWM",
               target, filtered, duty, load);
        float equilibrium = full_scale_rpm * duty / 1000.0f - load;
        speed += (equilibrium - speed) * step_ms / (1000.0f * time_constant_s);
        revolutions += speed * step_ms / 60000.0f;
    }
}

int main(void)
{
    puts("ms,mode,target_rpm,simulated_rpm,duty_permille,load_equivalent_rpm");
    run_case(0);
    run_case(1);
    return 0;
}
