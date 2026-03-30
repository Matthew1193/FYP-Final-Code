import RPi.GPIO as GPIO
import time
import os
import threading
import queue
import numpy as np
from PIL import Image
from picamzero import Camera

# HAILO IMPORTS
from hailo_platform import (HEF, VDevice, HailoStreamInterface, InferVStreams, 
                            ConfigureParams, InputVStreamParams, OutputVStreamParams, 
                            FormatType, HailoRTException)

PICO_GPIO_IN = 2
MODEL_PATH = "/usr/share/hailo-models/yolov8s_nms.hef" 

LABELS = {
    0: 'person', 1: 'bicycle', 2: 'car', 3: 'motorcycle', 5: 'bus', 
    7: 'truck', 15: 'cat', 16: 'dog', 24: 'backpack', 26: 'handbag', 28: 'suitcase'
} # add the whole coco list here

HOME_DIR = os.environ['HOME']
SAVE_PATH = f"{HOME_DIR}/capturedStills"
if not os.path.exists(SAVE_PATH):
    os.makedirs(SAVE_PATH)

GPIO.setmode(GPIO.BCM)
GPIO.setup(PICO_GPIO_IN, GPIO.IN, pull_up_down=GPIO.PUD_DOWN)
cam = Camera()

capture_queue = queue.Queue(maxsize=1)
image_queue = queue.Queue(maxsize=5)

def camera_worker():
    cam.focus_position = 0.0
    while True:
        _ = capture_queue.get()
        print("Trigger received...")
        try:
            frame = cam.capture_array()
            image_queue.put((frame, time.time()))
        except Exception as e:
            print(f"Camera Error: {e}")
        capture_queue.task_done()


def ai_processor_thread(hef_path):
    print(f"Initializing Hailo Device with AI model: {hef_path}")
    
    params = VDevice.create_params() # create connection to Hailo hardware accelerator

    try:
        with VDevice(params) as target:
            hef = HEF(hef_path) # Initialise the chip with the AI model 
            

            configure_params = ConfigureParams.create_from_hef(hef, interface=HailoStreamInterface.PCIe) # configure communication to use PCIe
            network_groups = target.configure(hef, configure_params)
            network_group = network_groups[0]
            network_group_params = network_group.create_params()

            input_params = InputVStreamParams.make(network_group)
            output_params = OutputVStreamParams.make(network_group, format_type=FormatType.FLOAT32) # returns a floating point number for the confidence in the detection
            

            input_vstream_info = hef.get_input_vstream_infos()[0] # retrieve information about the size of the image that the AI model is expecting
            model_h, model_w = input_vstream_info.shape[0], input_vstream_info.shape[1] # set size pictures are to be cropped to -> 640x640

            with network_group.activate(network_group_params):
                with InferVStreams(network_group, input_params, output_params) as infer_pipeline:
                    print("[AI] System Ready. Waiting for images...")

                    while True:
                        original_frame, timestamp = image_queue.get() # blocking call until a new image is placed in the queue
                        
                        try:
                            #  pre-process - prepare the image for inference
                            img = Image.fromarray(original_frame)
                            img_resized = img.resize((model_w, model_h))
                            input_data = np.array(img_resized)
                            input_data = np.expand_dims(input_data, axis=0) # add batch dimension -> (Batch Size, Height, Width, Colors)

                            raw_results = infer_pipeline.infer(input_data) # returns raw mathematical output of the neural network
                            detected_objects = []

                            for stream_name, batch_data in raw_results.items():
                                if len(batch_data) == 0: continue
                                class_list = batch_data[0] # batch_data[0] is the list of 80 classes for the first image

                                for class_id, detections in enumerate(class_list):
                                    
                                    if len(detections) == 0:
                                        continue

                                    for detection in detections:
                                        det = np.array(detection)
                                        
                                        score = 0.0
                                        if len(det) >= 5:
                                            score = det[4]
                                        
                                        if score > 0.50:
                                            label = LABELS.get(class_id, f"Class {class_id}")
                                            display_text = f"{label} ({int(score*100)}%)"
                                            detected_objects.append(display_text)
                                            print(f"   > Detected: {display_text}")

                            if detected_objects:
                                print(f"[Result] Found: {', '.join(detected_objects)}")
                                
                                if any("person" in s.lower() for s in detected_objects):
                                    filename = f"{SAVE_PATH}/person_{timestamp}.jpg"
                                    img.save(filename)
                                    print(f"   > Saved: {filename}")
                            else:
                                print("[Result] Clean")

                        except Exception as e:
                            pass

                        finally:
                            image_queue.task_done()

    except Exception as e:
        print(f"[AI Critical] Device initialization failed: {e}")


def gpio_callback(channel):
    try:
        capture_queue.put_nowait(True)
    except queue.Full:
        pass


if __name__ == "__main__":
    t_cam = threading.Thread(target=camera_worker, daemon=True).start()
    t_ai = threading.Thread(target=ai_processor_thread, args=(MODEL_PATH,), daemon=True).start()

    GPIO.add_event_detect(PICO_GPIO_IN, GPIO.RISING, callback=gpio_callback, bouncetime=100)

    print("System Running")
    
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        print("Stopping...")
    finally:
        GPIO.cleanup()