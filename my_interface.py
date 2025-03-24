import sys
import serial
import tkinter as tk
from tkinter import ttk
from threading import Thread

class QuadRotorGUI:
    def __init__(self, root, serial_port):
        self.root = root
        self.serial_port = serial_port
        self.ser = None

        # Set up the GUI
        self.root.title("Quad Rotor Interface")
        self.root.geometry("400x300")

        # Create labels to display data
        self.dtt_label = ttk.Label(root, text="DTT: N/A", font=("Arial", 12))
        self.dtt_label.pack(pady=5)

        self.mtr_label = ttk.Label(root, text="MTR: N/A", font=("Arial", 12))
        self.mtr_label.pack(pady=5)

        self.ypr_label = ttk.Label(root, text="YPR: N/A", font=("Arial", 12))
        self.ypr_label.pack(pady=5)

        self.acc_label = ttk.Label(root, text="ACC: N/A", font=("Arial", 12))
        self.acc_label.pack(pady=5)

        self.bat_label = ttk.Label(root, text="BAT: N/A", font=("Arial", 12))
        self.bat_label.pack(pady=5)

        self.bar_label = ttk.Label(root, text="BAR: N/A", font=("Arial", 12))
        self.bar_label.pack(pady=5)

        # Start serial communication in a separate thread
        self.serial_thread = Thread(target=self.read_serial_data, daemon=True)
        self.serial_thread.start()

    def read_serial_data(self):
        """Read data from the serial port and update the GUI."""
        try:
            self.ser = serial.Serial(self.serial_port, baudrate=115200, timeout=1)
            print(f"Serial port {self.serial_port} opened successfully.")
        except serial.SerialException as e:
            print(f"Failed to open serial port: {e}")
            return

        while True:
            try:
                if self.ser.in_waiting > 0:  # Check if data is available
                    line = self.ser.readline().decode('utf-8').strip()
                    if line:
                        print(f"Received: {line}")
                        self.update_gui(line)
                else:
                    # No data available, sleep for a short time to avoid busy-waiting
                    self.root.after(100)
            except serial.SerialException as e:
                print(f"Serial port error: {e}")
                break
            except UnicodeDecodeError as e:
                print(f"Decoding error: {e}")
                continue

    def update_gui(self, line):
        """Schedule GUI updates from the main thread."""
        self.root.after(0, self._update_gui, line)

    def _update_gui(self, line):
        """Update the GUI with the latest data."""
        print(f"Updating GUI with: {line}")
        if line.startswith("DTT:"):
            self.dtt_label.config(text=f"DTT: {line.split(':')[1].strip()}")
        elif line.startswith("MTR:"):
            self.mtr_label.config(text=f"MTR: {line.split(':')[1].strip()}")
        elif line.startswith("YPR"):
            # Split the line by spaces and take the values after "YPR"
            values = line.split()[1:]
            self.ypr_label.config(text=f"YPR: {', '.join(values)}")
        elif line.startswith("ACC"):
            # Split the line by spaces and take the values after "ACC"
            values = line.split()[1:]
            self.acc_label.config(text=f"ACC: {', '.join(values)}")
        elif line.startswith("BAT"):
            # Split the line by spaces and take the value after "BAT"
            value = line.split()[1] 
            self.bat_label.config(text=f"BAT: {value}")
        elif line.startswith("BAR"):
            # Split the line by spaces and take the value after "BAR"
            value = line.split()[1]
            self.bar_label.config(text=f"BAR: {value}")

def main(serial_port):
    root = tk.Tk()
    app = QuadRotorGUI(root, serial_port)
    root.mainloop()

if __name__ == "__main__":
    if len(sys.argv) != 2:               
        print("Usage: python my_interface.py <serial_port>")
        sys.exit(1)

    serial_port = sys.argv[1]
    main(serial_port)