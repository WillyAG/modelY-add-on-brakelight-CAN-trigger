
# Probably won't need this again
import pandas as pd
import numpy as np

# Hardcoded calibration factors from provided info
# Level offsets (accel_offset and gyro_offset)
accel_level_offsets = np.array([0.236681,-0.207323,-0.009914])
gyro_level_offsets = np.array([0.000544,0.000696,-0.000371])

# Instrument offsets and scales
inst_accel_offsets = np.array([0.16244, -0.03418, 8.58997])
inst_gyro_offsets = np.array([-0.05230, -0.02651, -0.02412])
inst_accel_scales = np.array([0.87508, 0.87155, 0.85694])

# Input and output file paths
input_file = r'D:\Projects\data.csv'
output_file = r'D:\Projects\dataRaw.csv'

# Column names for clarity (15 columns, dr_mark_event will be '' or NaN where missing)
column_names = [
    'dr_mark_data', 'dr_brake_real', 'dr_is_stable', 'dr_TA_diff',
    'dr_ax', 'dr_ay', 'dr_az', 'dr_gx', 'dr_gy', 'dr_gz',
    'dr_acc_pitch_mean', 'dr_timestamp', 'dr_DT', 'dr_label', 'dr_mark_event'
]

# Read the CSV without header (handles variable row lengths by padding with NaN)
df = pd.read_csv(input_file, header=None, skipinitialspace=True)

# Assign column names (assumes up to 15 columns; extra ignored, short rows get NaN)
df.columns = column_names[:len(df.columns)]

# Ensure we have at least 14 columns; add missing if needed (unlikely)
while len(df.columns) < 15:
    df['dr_mark_event'] = np.nan
    df.columns = column_names[:len(df.columns)]

# Extract adjusted values (columns 4-9: ax to gz)
adjusted_accel = df.iloc[:, 4:7].values  # ax, ay, az
adjusted_gyro = df.iloc[:, 7:10].values  # gx, gy, gz

# Reverse calibration for acceleration
# raw_accel = (adjusted_accel + accel_level_offsets) / inst_accel_scales + inst_accel_offsets
temp_accel = adjusted_accel + accel_level_offsets
raw_accel = (temp_accel / inst_accel_scales) + inst_accel_offsets

# Reverse calibration for gyro (no scale, just offsets)
# raw_gyro = adjusted_gyro + inst_gyro_offsets + gyro_level_offsets
raw_gyro = adjusted_gyro + inst_gyro_offsets + gyro_level_offsets

# Replace the adjusted columns with raw values
df.iloc[:, 4:7] = raw_accel
df.iloc[:, 7:10] = raw_gyro

# Rename columns to indicate raw (optional, but keeps structure)
df.rename(columns={
    'dr_ax': 'dr_ax_raw',
    'dr_ay': 'dr_ay_raw',
    'dr_az': 'dr_az_raw',
    'dr_gx': 'dr_gx_raw',
    'dr_gy': 'dr_gy_raw',
    'dr_gz': 'dr_gz_raw'
}, inplace=True)

# Ensure integer types for bools and timestamp, with coercion for any bad values (e.g., strings like 'BR')
int_cols = ['dr_mark_data', 'dr_brake_real', 'dr_is_stable', 'dr_timestamp']
for col in int_cols:
    if col in df.columns:
        # Coerce non-numeric to NaN, then to nullable int
        df[col] = pd.to_numeric(df[col], errors='coerce').astype('Int64')

# Optional debug: Check for non-numeric values in int columns
# Uncomment to see issues
# non_numeric = {}
# for col in int_cols:
#     bad_mask = pd.to_numeric(df[col], errors='coerce').isna() & df[col].notna()
#     bad_values = df.loc[bad_mask, col].unique()
#     if len(bad_values) > 0:
#         non_numeric[col] = bad_values
# print("Non-numeric in int columns:", non_numeric)

# Round float columns to 6 decimal places to match original precision
float_cols = [
    'dr_TA_diff', 'dr_ax_raw', 'dr_ay_raw', 'dr_az_raw',
    'dr_gx_raw', 'dr_gy_raw', 'dr_gz_raw', 'dr_acc_pitch_mean', 'dr_DT', 'dr_label'
]
for col in float_cols:
    if col in df.columns:
        df[col] = df[col].round(6)

# Write to output CSV, no index, NaN as empty string for mark_event
df.to_csv(output_file, index=False, na_rep='')

print(f"Conversion complete. Processed {len(df)} rows.")
print(f"Output saved to {output_file}")

# Optional: Print first few rows for verification
print("\nFirst 5 rows of raw data:")
print(df.head())