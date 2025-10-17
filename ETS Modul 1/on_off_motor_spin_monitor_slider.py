import serial
import threading
import tkinter as tk
from tkinter import ttk

# --- Inisialisasi serial (ubah COM sesuai port) ---
arduino = serial.Serial('COM5', 115200, timeout=1)

# --- Fungsi untuk membaca data dari Arduino ---
def baca_serial():
    while True:
        try:
            line = arduino.readline().decode().strip()
            if line.startswith("RPM:"):
                rpm_value = line.split(":")[1]
                rpm_label.config(text=f"{rpm_value} RPM")
            elif line != "":
                status_label.config(text=f"Status: {line}")
        except:
            pass

# --- Fungsi kontrol motor ---
def motor_on():
    arduino.write(b'ON\n')
    status_label.config(text="Status: Motor ON")

def motor_off():
    arduino.write(b'OFF\n')
    status_label.config(text="Status: Motor OFF")

def ubah_pwm(value):
    cmd = f"PWM:{int(float(value))}\n"
    arduino.write(cmd.encode())

# --- GUI Setup ---
root = tk.Tk()
root.title("Monitor & Kontrol Motor DC")
root.geometry("400x300")
root.resizable(False, False)

# Label Judul
ttk.Label(root, text="⚙️  Kontrol Motor DC", font=("Segoe UI", 14, "bold")).pack(pady=10)

# Slider Kecepatan
ttk.Label(root, text="Kecepatan Motor (PWM)").pack()
slider = ttk.Scale(root, from_=0, to=255, orient="horizontal", command=ubah_pwm)
slider.pack(fill="x", padx=40, pady=10)

# Tombol ON/OFF
frame_buttons = ttk.Frame(root)
frame_buttons.pack(pady=10)
ttk.Button(frame_buttons, text="ON", command=motor_on).grid(row=0, column=0, padx=10)
ttk.Button(frame_buttons, text="OFF", command=motor_off).grid(row=0, column=1, padx=10)

# Label RPM
ttk.Label(root, text="Kecepatan (RPM):", font=("Segoe UI", 10)).pack()
rpm_label = ttk.Label(root, text="0 RPM", font=("Segoe UI", 12, "bold"), foreground="blue")
rpm_label.pack(pady=5)

# Status
status_label = ttk.Label(root, text="Status: Menunggu perintah...", font=("Segoe UI", 9))
status_label.pack(pady=10)

# Thread pembaca serial
threading.Thread(target=baca_serial, daemon=True).start()

root.mainloop()
