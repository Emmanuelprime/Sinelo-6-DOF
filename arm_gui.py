import threading
import time
import tkinter as tk
from tkinter import ttk
from sinelo.runtime import SineloRuntime


sinelo = SineloRuntime(port="COM19")
sinelo.set_debug(True)
sinelo.start()
time.sleep(2)
sinelo.home()
time.sleep(5)

last_move_time = 0

def move_servo_threaded(servo, value):
    global last_move_time
    current_val = int(float(value))
    
    current_time = time.time()
    if current_time - last_move_time < 0.05:
        return
    last_move_time = current_time

    def background_move():
        try:
            sinelo.move_joint(servo, current_val)
            sinelo._wait_for_completion(timeout=30.0)
            print(f"Servo {servo} moved to {current_val} complete!")
        except Exception as e:
            print(f"Movement failed for {servo}: {e}")
    threading.Thread(target=background_move, daemon=True).start()

def go_home():
    def background_home():
        try:
            sinelo.home()
            print("Robot homed successfully!")
        except Exception as e:
            print(f"Home failed: {e}")
    threading.Thread(target=background_home, daemon=True).start()

window = tk.Tk()
window.title("Sinelo Robot Control")
window.geometry("400x650")


def create_servo_control(parent, name, servo_key, min_val, max_val, default_val):
    frame = tk.Frame(parent)
    frame.pack(pady=5, fill='x', padx=20)

    header_frame = tk.Frame(frame)
    header_frame.pack(fill='x')
    
    label = tk.Label(header_frame, text=f"{name} Angle (deg):", font=("Arial", 8, "bold"))
    label.pack(side='left')
    
    val_label = tk.Label(header_frame, text=str(default_val), font=("Arial", 8))
    val_label.pack(side='right')
    
    def on_slider_change(val):
        val_int = int(float(val))
        val_label.config(text=str(val_int))
        move_servo_threaded(servo_key, val_int)

    slider = ttk.Scale(
        frame, 
        from_=min_val, 
        to=max_val, 
        orient="horizontal", 
        command=on_slider_change, 
        value=default_val
    )
    slider.pack(fill='x', pady=2)
    return slider

create_servo_control(window, "Base", "base", 0, 180, 90)
create_servo_control(window, "Shoulder", "shoulder", 0, 180, 130)
create_servo_control(window, "Elbow", "elbow", 0, 180, 180)
create_servo_control(window, "Wrist", "wrist", 0, 180, 180)
create_servo_control(window, "Twist", "twist", 0, 180, 180)
create_servo_control(window, "Gripper", "gripper", 30, 80, 80)

home_button = tk.Button(window, text='Home Robot', command=go_home, bg="#ffcccc", font=("Arial", 9, "bold"))
home_button.pack(pady=15)

window.mainloop()