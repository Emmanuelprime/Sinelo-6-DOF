import threading
import time
import tkinter as tk
from tkinter import ttk
from sinelo.runtime import SineloRuntime
from sinelo_kinematics.forward_kinematics import ForwardKinematics
from sinelo_kinematics.sqp_solver import SQPSolver

fk = ForwardKinematics()
solver = SQPSolver(fk_solver=fk)

sinelo = SineloRuntime(port="COM19")
sinelo.set_debug(True)
sinelo.start()
time.sleep(2)

def wait_for_move(timeout=30.0):
    try:
        sinelo._wait_for_completion(timeout=timeout)
        print("  Movement completed successfully!")
        return True
    except Exception as e:
        print(f"  Movement failed: {e}")
        return False

def go_home():
    def background_home():
        try:
            sinelo_label.config(text="Homing Robot...", font=("Arial", 8, "bold"), fg="blue")
            sinelo.home()
            sinelo_label.config(text="Robot Homed!", font=("Arial", 8, "bold"), fg="green")
        except Exception as e:
            sinelo_label.config(text=f"Error: {e}", font=("Arial", 8, "bold"), fg="red")
    
    threading.Thread(target=background_home, daemon=True).start()

def solve_ik():
    try:
        x = float(x_entry.get().strip())
        y = float(y_entry.get().strip())
        z = float(z_entry.get().strip())
    except ValueError:
        ik_res_label.config(text="Please enter valid numbers!", font=("Arial", 8, "bold"), fg="orange")
        return

    def background_solve():
        try:
            ik_res_label.config(text="Calculating IK...", font=("Arial", 8, "bold"), fg="blue")
            res = solver.solve((x, y, z))
            
            if res['success']:
                angles = [int(a) for a in res['solution_deg'][:4]]
                ik_res_label.config(text=f"Solution angles: {str(angles)}", font=("Arial", 8, "bold"), fg="green")
                
                time.sleep(0.5)
                sinelo_label.config(text="Moving Sinelo...", font=("Arial", 8, "bold"), fg="blue")
                
                sinelo.move_all(angles + [180, 80])
                if wait_for_move():
                    sinelo_label.config(text="Movement Complete!", font=("Arial", 8, "bold"), fg="green")
                else:
                    sinelo_label.config(text="Move timed out", font=("Arial", 8, "bold"), fg="yellow")
            else:
                ik_res_label.config(text="No valid Solution found", font=("Arial", 8, "bold"), fg="red")
        except Exception as e:
            sinelo_label.config(text=f"Error: {e}", font=("Arial", 8, "bold"), fg="red")

    threading.Thread(target=background_solve, daemon=True).start()

window = tk.Tk()
window.title("Sinelo Kinematics controller")
window.geometry("300x380")

x_label = tk.Label(window, text="Enter x")
x_label.pack()
x_entry = tk.Entry(window)
x_entry.pack()

y_label = tk.Label(window, text="Enter y")
y_label.pack()
y_entry = tk.Entry(window)
y_entry.pack()

z_label = tk.Label(window, text="Enter z")
z_label.pack()
z_entry = tk.Entry(window)
z_entry.pack()

solve_button = tk.Button(window, text="Solve IK & Move", command=solve_ik, bg='green', fg='white', font=("Arial", 8, "bold"))
solve_button.pack(pady=10)

home_button = tk.Button(window, text='Home Robot', command=go_home, bg="#ffcccc", font=("Arial", 9, "bold"))
home_button.pack(pady=5)

ik_res_label = tk.Label(window, text="")
ik_res_label.pack(pady=5)

sinelo_label = tk.Label(window, text="")
sinelo_label.pack(pady=5)

window.mainloop()