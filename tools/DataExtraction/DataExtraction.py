import pandas as pd
import os

# Config
INPUT_FILE = r'D:\Projects\data.csv'
OUTPUT_FILE = r'D:\Projects\extracted_brake_windows.csv'
TRIM_WINDOW = 50  # 50 before + 50 after = 101 rows per event (including the brake row)

# Load data
df = pd.read_csv(INPUT_FILE, names=[
    'mark', 'tesla_brakelight', 'is_stable', 'TA_diff', 'ax', 'ay', 'az',
    'gx', 'gy', 'gz', 'acc_pitch_mean', 'timestamp', 'DT', 'dr_label', 'mark_event'],
    skipinitialspace=True, engine='python', on_bad_lines='skip')

# Find brake events
braking = df[df['dr_label'] != 0.0]
brake_indices = braking.index.tolist()

# Extract windows
extracted_rows = []
for idx in brake_indices:
    start = max(0, idx - TRIM_WINDOW)
    end = min(len(df), idx + TRIM_WINDOW + 1)
    window = df.iloc[start:end]
    extracted_rows.append(window)

# Concat and save (drops duplicates if overlapping windows)
extracted_df = pd.concat(extracted_rows, ignore_index=True).drop_duplicates()
extracted_df.to_csv(OUTPUT_FILE, index=False, header=False)  # No header to match original format

print(f"Extracted {len(extracted_df)} rows from {len(brake_indices)} brake events to {OUTPUT_FILE}")