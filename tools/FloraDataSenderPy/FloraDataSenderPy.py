# FloraDataSenderPy Version 1.1 - Sends CSV rows, plots 9 generic fields, optimized for speed
import serial
import matplotlib.pyplot as plt
import csv
import time

try:
    ser = serial.Serial('COM8', 115200, timeout=1)
    time.sleep(1)

    with open('D:\\Projects\\data.txt', 'r') as in_file:
        rows = list(csv.reader(in_file))
        with open('D:\\Projects\\output.csv', 'w', newline='') as out_file:
            writer = csv.writer(out_file)
            writer.writerow(['field1', 'field2', 'field3', 'field4', 'field5', 'field6', 'field7', 'field8', 'field9'])

            plt.ion()
            fig, ax = plt.subplots()
            ax.set_title('Flora Computed Results')
            ax.set_xlabel('Time (points)')
            ax.set_ylabel('Values')
            time_data = []
            data1, data2, data3, data4, data5, data6, data7, data8, data9 = [], [], [], [], [], [], [], [], []
            line1, = ax.plot([], [], 'r-', label='/*1*/')
            line2, = ax.plot([], [], 'g-', label='/*2*/')
            line3, = ax.plot([], [], 'b-', label='/*3*/')
            line4, = ax.plot([], [], 'c-', label='/*4*/')
            line5, = ax.plot([], [], 'm-', label='/*5*/')
            line6, = ax.plot([], [], 'y-', label='/*6*/')
            line7, = ax.plot([], [], 'k-', label='/*7*/')
            line8, = ax.plot([], [], 'r--', label='/*8*/')
            line9, = ax.plot([], [], 'g--', label='/*9*/')
            ax.legend()
            point_count = 0

            for row in rows:
                if len(row) == 9:
                    ser.write((','.join(row) + '\n').encode())
                    response = ser.readline().decode().strip()
                    if response and len(response.split(',')) == 9:
                        response_row = response.split(',')
                        writer.writerow(response_row)

                        time_data.append(point_count)
                        data1.append(float(response_row[0]))
                        data2.append(float(response_row[1]))
                        data3.append(float(response_row[2]))
                        data4.append(float(response_row[3]))
                        data5.append(float(response_row[4]))
                        data6.append(float(response_row[5]))
                        data7.append(float(response_row[6]))
                        data8.append(float(response_row[7]))
                        data9.append(float(response_row[8]))
                        point_count += 1

                        if len(time_data) > 500:
                            time_data.pop(0)
                            data1.pop(0)
                            data2.pop(0)
                            data3.pop(0)
                            data4.pop(0)
                            data5.pop(0)
                            data6.pop(0)
                            data7.pop(0)
                            data8.pop(0)
                            data9.pop(0)

                        if point_count % 10 == 0:  # Batch plot updates
                            line1.set_data(time_data, data1)
                            line2.set_data(time_data, data2)
                            line3.set_data(time_data, data3)
                            line4.set_data(time_data, data4)
                            line5.set_data(time_data, data5)
                            line6.set_data(time_data, data6)
                            line7.set_data(time_data, data7)
                            line8.set_data(time_data, data8)
                            line9.set_data(time_data, data9)
                            ax.relim()
                            ax.autoscale_view()
                            plt.draw()
                            plt.pause(0.001)
                    time.sleep(0.01)

    ser.close()
    plt.ioff()
    plt.show()
except Exception as e:
    print(f"Error: {e}")
    if 'ser' in locals():
        ser.close()
    input('Press Enter to exit...')