# OpenMV 二合一代码：巡线 (Mode 1) + 神经网络找图 (Mode 2) + 状态指示灯 (终极修复版)
import sensor, image, math, uos, gc, ml
from pyb import UART, LED
from pid import PID

uart = UART(3, 115200)

# ==========================================
# --- LED 指示灯初始化与控制函数 ---
# ==========================================
red_led   = LED(1)
green_led = LED(2)
blue_led  = LED(3)

# 全局状态变量定义
current_mode = 1 # 1:巡线, 2:图像识别
isQQQVGA = 0     # 巡线分辨率
isQVGA = 0       # 识图分辨率
mode = 0
cnt = 0
has_reported = 0

# ==========================================
# --- Mode 1 (巡线) 参数与初始化 ---
# ==========================================
THRESHOLD_BLACK = (0, 35, -128, 127, -128, 127)
rho_pid = PID(p=0.6, i=0)
theta_pid = PID(p=0.02, i=0)

# ==========================================
# --- Mode 2 (FOMO 神经网络) 参数与初始化 ---
# ==========================================
min_confidence = 0.5
net = None
labels = None

try:
    net = ml.Model("trained.tflite", load_to_fb=uos.stat('trained.tflite')[6] > (gc.mem_free() - (64*1024)))
except Exception as e:
    raise Exception('模型加载失败，检查 tflite 文件是否在U盘里? (' + str(e) + ')')

try:
    labels = [line.rstrip('\n') for line in open("labels.txt")]
except Exception as e:
    raise Exception('标签加载失败，检查 labels.txt 是否在U盘里? (' + str(e) + ')')

threshold_list = [(math.ceil(min_confidence * 255), 255)]

def fomo_post_process(model, inputs, outputs):
    ob, oh, ow, oc = model.output_shape[0]
    x_scale = inputs[0].roi[2] / ow
    y_scale = inputs[0].roi[3] / oh
    scale = min(x_scale, y_scale)
    x_offset = ((inputs[0].roi[2] - (ow * scale)) / 2) + inputs[0].roi[0]
    y_offset = ((inputs[0].roi[3] - (ow * scale)) / 2) + inputs[0].roi[1]
    l = [[] for i in range(oc)]
    for i in range(oc):
        img = image.Image(outputs[0][0, :, :, i] * 255)
        blobs = img.find_blobs(
            threshold_list, x_stride=1, y_stride=1, area_threshold=1, pixels_threshold=1
        )
        for b in blobs:
            rect = b.rect()
            x, y, w, h = rect
            score = img.get_statistics(thresholds=threshold_list, roi=rect).l_mean() / 255.0
            x = int((x * scale) + x_offset)
            y = int((y * scale) + y_offset)
            w = int(w * scale)
            h = int(h * scale)
            l[i].append((x, y, w, h, score))
    return l

# ==========================================
# --- 主循环 ---
# ==========================================
while True:
    # 1. 监听 ESP32 发来的模式切换指令
    if(uart.any()):
        data = uart.read(1)
        print(data) #test
        if(data == b'\x01' and cnt == 0):
            mode = b'\x01'
            cnt = 1
            isQQQVGA = 0 #进 数字识别模式 重置 巡线分辨率标志
        if(data == b'\x02' and cnt == 1):
            mode = b'\x02'
            cnt = 0
            has_reported = 0
            isQVGA = 0   #进 巡线模式 重置 数字识别分辨率标志


    if mode == b'\x01':  ##巡线！！！

        if(isQQQVGA == 0):
            #初始化摄像头
            LED(1).on()
            LED(2).on()
            LED(3).on()

            sensor.reset()
            sensor.set_hmirror(1)            #水平翻转
            sensor.set_vflip(1)              #竖直翻转
            sensor.set_pixformat(sensor.RGB565)
            sensor.set_framesize(sensor.QQQVGA) #80x60
            # sensor.skip_frames(time=500)

            isQQQVGA = 1

        else:
            img = sensor.snapshot().binary([THRESHOLD_BLACK])
            line = img.get_regression([(100,100)], robust=True)
            output_val = 0
            if line:
                rho_err = abs(line.rho()) - img.width()/2
                if line.theta() > 90:
                    theta_err = line.theta() - 180
                else:
                    theta_err = line.theta()
                img.draw_line(line.line(), color=127)
                if line.magnitude() > 8:
                    output = rho_pid.get_pid(rho_err, 1) + theta_pid.get_pid(theta_err, 1)
                    if output < 0:
                        output = abs(output) + 100
                    output_val = int(round(output))

            uart.write("O{}S0T0a0b0A0B0\n".format(output_val))


    if mode == b'\x02':  ##识图！！！

        if(isQVGA == 0):
            LED(1).off()
            LED(2).off()
            LED(3).on()

            sensor.reset()
            sensor.set_hmirror(1)            #水平翻转
            sensor.set_vflip(1)              #竖直翻转
            sensor.set_pixformat(sensor.RGB565)
            sensor.set_framesize(sensor.QVGA) #320x240

            isQVGA = 1

        else:
            img = sensor.snapshot()
            # detected_flag = False

            # 进行神经网络预测
            for i, detection_list in enumerate(net.predict([img], callback=fomo_post_process)):
                if i == 0: continue
                if len(detection_list) == 0: continue

                for x, y, w, h, score in detection_list:
                    code = labels[i]

                    # 画面标记 (框出目标位置)
                    center_x = math.floor(x + (w / 2))
                    center_y = math.floor(y + (h / 2))
                    img.draw_circle((center_x, center_y, 12), color=(0, 255, 0))

                    if has_reported == 0:
                        uart.write("{}\n".format(code))
                        print("检测到目标: {} (置信度: {:.2f})".format(code, score))
                        has_reported = 1

                #     detected_flag = True
                #     break

                # if detected_flag:
                #     break