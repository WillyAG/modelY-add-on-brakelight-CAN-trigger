import struct
import os

# Specify input and output file paths
input_file = r"D:\Projects\data.bin"  # Update if needed
output_file = r"D:\Projects\data.csv"  # Update to desired path

# Valid mark_event labels (all possible labels from handleSerialCommands)
valid_labels = {'', 'SL', 'BS', 'BF', 'AF', 'AS', 'SB', 'HL', 'RB', 'WB'}

# Check if input file exists
if not os.path.exists(input_file):
    print(f"Error: Input file {input_file} not found!")
    exit(1)

print(f"Starting conversion of {input_file} to {output_file}...")

with open(input_file, "rb") as f, open(output_file, "w") as csv_file:
    # Write CSV header
    csv_file.write("Record,mark_data,brake_real,ax_g,ay_g,az_g,gx_deg_s,gy_deg_s,gz_deg_s,DT_s,mark_event,timestamp\n")
    record_num = 0
    while True:
        data = f.read(38)
        if not data:
            break
        if len(data) != 38:
            print(f"Error: Record {record_num} has {len(data)} bytes, expected 38")
            csv_file.write(f"Error: Record {record_num} has {len(data)} bytes, expected 38\n")
            break
        try:
            mark_data, brake_real, ax, ay, az, gx, gy, gz, DT, mark_event, timestamp = struct.unpack("<BB7f4sL", data)
            # Decode mark_event as raw bytes, keep up to 2 chars, validate
            mark_event = mark_event[:2].decode('ascii', errors='ignore').rstrip('\0')
            # Ensure only valid labels; set to empty if invalid
            mark_event = mark_event if mark_event in valid_labels else ''
            mark_data = bool(mark_data)
            # Write CSV row
            csv_file.write(f"{record_num},{mark_data},{brake_real},"
                          f"{ax:.6f},{ay:.6f},{az:.6f},{gx:.6f},{gy:.6f},{gz:.6f},{DT:.6f},"
                          f"{mark_event},{timestamp}\n")
            # Progress update every 100 records
            if record_num % 100 == 0:
                print(f"Processed {record_num} records...")
        except struct.error as e:
            print(f"Error unpacking record {record_num}: {e}")
            csv_file.write(f"Error unpacking record {record_num}: {e}\n")
            break
        record_num += 1

print(f"Conversion complete! Output written to {os.path.abspath(output_file)}")
print(f"Total records processed: {record_num}")