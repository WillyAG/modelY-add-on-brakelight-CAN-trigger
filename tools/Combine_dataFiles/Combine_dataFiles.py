import pandas as pd
import numpy as np
import struct
import os

# Define paths
new_csv_file = r'D:\Projects\data.csv'  # New CSV from SD card
new_bin_file = r'D:\Projects\data.bin'  # New BIN from SD card
master_csv_file = r'D:\Projects\master_data.csv'  # Master CSV
master_bin_file = r'D:\Projects\master_data.bin'  # Master BIN

# DataRecord structure for binary file (91 bytes)
# Format: 3 bools (3B), 5 doubles (5*8=40), 1 unsigned long (L=4), 4-char string (4s)
struct_format = '<BBB5dL2d4s'

# Combine data.csv
if os.path.exists(new_csv_file):
    # Read new CSV
    df_new = pd.read_csv(new_csv_file, names=[
        'mark', 'brake_real', 'is_stable', 'TA_diff', 'ax', 'ay', 'az',
        'gx', 'gy', 'gz', 'acc_pitch_mean', 'timestamp', 'DT', 'dr_label', 'mark_event'],
        skipinitialspace=True, engine='python', on_bad_lines='skip')
    
    # Append to master CSV (create if doesn't exist)
    if os.path.exists(master_csv_file):
        df_master = pd.read_csv(master_csv_file, names=[
            'mark', 'brake_real', 'is_stable', 'TA_diff', 'ax', 'ay', 'az',
            'gx', 'gy', 'gz', 'acc_pitch_mean', 'timestamp', 'DT', 'dr_label', 'mark_event'],
            skipinitialspace=True, engine='python', on_bad_lines='skip')
        df_combined = pd.concat([df_master, df_new], ignore_index=True)
    else:
        df_combined = df_new
    
    # Save to master CSV
    df_combined.to_csv(master_csv_file, index=False, header=False)
    print(f"Appended {len(df_new)} rows to {master_csv_file}")

# Combine data.bin
if os.path.exists(new_bin_file):
    # Read new BIN
    new_records = []
    with open(new_bin_file, 'rb') as f:
        while True:
            data = f.read(91)  # 91 bytes per DataRecord
            if not data:
                break
            record = struct.unpack(struct_format, data)
            new_records.append(record)
    
    # Append to master BIN (create if doesn't exist)
    with open(master_bin_file, 'ab') as f:
        for record in new_records:
            f.write(struct.pack(struct_format, *record))
    
    print(f"Appended {len(new_records)} records to {master_bin_file}")
