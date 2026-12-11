# Tích hợp embedded

Target `fusion_embedded` chỉ cung cấp phần điều phối callback. Không có global
state, HAL hoặc RTOS; mỗi task/context do caller cấp bộ nhớ. Gọi tuần tự cho mỗi
context; nếu ISR và task cùng truy cập thì app phải đồng bộ.

```c
#include "fusion_task.h"

static fusion_task_t task; /* Tránh đặt context trên stack ISR. */

static bool read_imu(void *user, fusion_sample_t *s) {
    /* Kiểm tra mẫu mới/read success trước khi cập nhật timestamp.
     * Điền accel_g, gyro_rad_s, mag_body sau calibration và axis mapping.
     * s->dt_s = elapsed_timer_ticks * seconds_per_tick;
     * s->mag_fresh = có mẫu từ mới;
     * Giữ mag cũ nếu chưa có mẫu mới; không có sensor thì mag_body={0}.
     */
    (void)user;
    (void)s;
    return false; /* Thay bằng driver board thực tế. */
}

static void publish(void *user, const fusion_result_t *r) {
    (void)user;
    /* Gửi r qua UART/CAN/ROS packet hoặc lưu lại. */
    (void)r;
}

void app_init(void) {
    fusion_options_t options;
    options_default(&options);
    if (fusion_task_init(&task, &options, read_imu, publish, NULL)) {
        /* Báo lỗi init. */
    }
}

void app_tick(void) {
    fusion_task_status_t status = fusion_task_poll(&task);
    if (status == FUSION_TASK_ERROR) {
        /* Báo mẫu lỗi; không có callback publish ở bước này. */
    }
}
```

Callback `read_imu=false` nghĩa là chưa có mẫu: filter không chạy. Lỗi đọc driver
cũng có thể trả false; nếu cần phân biệt lỗi driver và idle thì app tự lưu trạng
thái đó. Callback `publish` được gọi đồng bộ; không giữ con trỏ result sau khi
callback kết thúc, hãy copy nếu cần dùng về sau. Có thể truyền publish=NULL.

Startup và process giữ nguyên filter firmware. Ví dụ này chưa thay driver/vòng
lặp bên `app/embed/inhouse` và chưa flash MCU. Khi chuyển board thực tế, dùng đúng
scale, trục, dt và nhịp mag của `Core/Src/main_app.c` cũ.
