import re
import matplotlib.pyplot as plt

def plot_correction_values(terminal_data):
    """Extract and plot yaw, pitch, and roll correction values."""
    pattern = r"Yaw correction:\s*(-?\d+)\s*Pitch correction:\s*(-?\d+)\s*Roll correction:\s*(-?\d+)"
    matches = re.findall(pattern, terminal_data)
    
    if not matches:
        print("No correction data found!")
        return
    
    yaw_correction = [int(m[0]) for m in matches]
    pitch_correction = [int(m[1]) for m in matches]
    roll_correction = [int(m[2]) for m in matches]
    time_steps = list(range(len(matches)))

    plt.figure(figsize=(10, 6))  # Create a new figure for correction values

    plt.subplot(3, 1, 1)
    plt.plot(time_steps, yaw_correction, label="Yaw Correction", color="r")
    plt.title("Yaw Correction over Time")
    plt.xlabel("Time Step")
    plt.ylabel("Yaw Correction")
    plt.legend()

    plt.subplot(3, 1, 2)
    plt.plot(time_steps, pitch_correction, label="Pitch Correction", color="b")
    plt.title("Pitch Correction over Time")
    plt.xlabel("Time Step")
    plt.ylabel("Pitch Correction")
    plt.legend()

    plt.subplot(3, 1, 3)
    plt.plot(time_steps, roll_correction, label="Roll Correction", color="g")
    plt.title("Roll Correction over Time")
    plt.xlabel("Time Step")
    plt.ylabel("Roll Correction")
    plt.legend()

    plt.tight_layout()
    plt.show(block=False)  # Show without blocking execution


def plot_raw_sensor_data(terminal_data):
    """Extract and plot raw accelerometer and gyroscope data."""
    pattern = (r"Raw Acc: Yaw Acc: (-?\d+) Pitch Acc: (-?\d+) Roll Acc: (-?\d+) \| "
               r"Yaw Gyro: (-?\d+) Pitch Gyro: (-?\d+) Roll Gyro: (-?\d+)")
    matches = re.findall(pattern, terminal_data)

    if not matches:
        print("No raw sensor data found!")
        return

    yaw_acc = [int(m[0]) for m in matches]
    pitch_acc = [int(m[1]) for m in matches]
    roll_acc = [int(m[2]) for m in matches]
    yaw_gyro = [int(m[3]) for m in matches]
    pitch_gyro = [int(m[4]) for m in matches]
    roll_gyro = [int(m[5]) for m in matches]
    time_steps = list(range(len(matches)))

    plt.figure(figsize=(10, 6))  # Create a new figure for raw sensor data

    plt.subplot(3, 1, 1)
    plt.plot(time_steps, yaw_acc, label="Yaw Acc", color="r")
    plt.plot(time_steps, yaw_gyro, label="Yaw Gyro", color="r", linestyle="dashed")
    plt.title("Yaw Accelerometer & Gyro")
    plt.xlabel("Time Step")
    plt.ylabel("Yaw")
    plt.legend()

    plt.subplot(3, 1, 2)
    plt.plot(time_steps, pitch_acc, label="Pitch Acc", color="b")
    plt.plot(time_steps, pitch_gyro, label="Pitch Gyro", color="b", linestyle="dashed")
    plt.title("Pitch Accelerometer & Gyro")
    plt.xlabel("Time Step")
    plt.ylabel("Pitch")
    plt.legend()

    plt.subplot(3, 1, 3)
    plt.plot(time_steps, roll_acc, label="Roll Acc", color="g")
    plt.plot(time_steps, roll_gyro, label="Roll Gyro", color="g", linestyle="dashed")
    plt.title("Roll Accelerometer & Gyro")
    plt.xlabel("Time Step")
    plt.ylabel("Roll")
    plt.legend()

    plt.tight_layout()
    plt.show(block=False)  # Show without blocking execution


# Read terminal output from file
with open("output.log", "r") as file:
    terminal_data = file.read()

# Plot both graphs in separate windows
plot_correction_values(terminal_data)
plot_raw_sensor_data(terminal_data)

# Keep plots open until user closes them
plt.show()
