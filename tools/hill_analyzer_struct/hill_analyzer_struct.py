import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
from scipy.signal import savgol_filter  # For optional smoothing alternative
import os

# Configuration (tune these)
CSV_FILE = r'D:\projects\data.csv'  # Full path to your CSV
OUTPUT_FILE = r'D:\projects\steepHils.txt'  # Output text summary
MIN_HILL_STEEPNESS = 5.0  # Degrees: Ignore flats < this
MIN_SEGMENT_DURATION = 1.0  # Seconds: Min length for a "hill" segment
ROLLING_WINDOW = 50  # Samples for rolling mean smoothing (adjust for your sampling rate)
USE_SAVGOL = False  # True: Use Savitzky-Golay filter instead (smoother for noisy data)
TOP_N_HILLS = 5  # Number of steepest hills to report

# Column mappings from DataRecord struct (0-based indices for headerless CSV)
# We read the first 14 columns (up to dr_label); ignore optional dr_mark_event (last, often blank)
COL_NAMES = [
    'dr_mark_data', 'dr_brake_real', 'dr_is_stable', 'dr_TA_diff',
    'dr_ax_raw', 'dr_ay_raw', 'dr_az_raw',
    'dr_gx_raw', 'dr_gy_raw', 'dr_gz_raw',
    'dr_acc_pitch_mean', 'dr_timestamp', 'dr_DT', 'dr_label'
]
COL_TIMESTAMP = COL_NAMES[11]  # 'dr_timestamp'
COL_AX = COL_NAMES[4]          # 'dr_ax_raw'
COL_AZ = COL_NAMES[6]          # 'dr_az_raw'
COL_LABEL = COL_NAMES[13]      # 'dr_label'
COL_MARK_DATA = COL_NAMES[0]   # 'dr_mark_data'

# Load data (headerless CSV; read first 14 columns to skip optional blank dr_mark_event)
try:
    df = pd.read_csv(CSV_FILE, header=None, names=COL_NAMES, usecols=range(14), skipinitialspace=True)
except Exception as e:
    print(f"Error reading CSV: {e}. Check file path and format.")
    exit(1)

# Ensure required columns exist (now assigned by name)
required_cols = [COL_TIMESTAMP, COL_AX, COL_AZ, COL_LABEL, COL_MARK_DATA]
missing = [col for col in required_cols if col not in df.columns]
if missing:
    print(f"Error: Missing columns after assignment: {missing}. Verify CSV has at least 14 columns per row.")
    exit(1)

# Convert types (bools as int, timestamp as numeric, etc.)
for col in ['dr_mark_data', 'dr_brake_real', 'dr_is_stable']:
    if col in df.columns:
        df[col] = pd.to_numeric(df[col], errors='coerce').astype('int')
df[COL_TIMESTAMP] = pd.to_numeric(df[COL_TIMESTAMP], errors='coerce')
df[COL_AX] = pd.to_numeric(df[COL_AX], errors='coerce')
df[COL_AZ] = pd.to_numeric(df[COL_AZ], errors='coerce')
df[COL_LABEL] = pd.to_numeric(df[COL_LABEL], errors='coerce')

# Drop rows with NaN in key columns
df = df.dropna(subset=required_cols)

# Store original row indices for sequence-based logic
df = df.reset_index(drop=True)  # Ensure 0-based row indices reflect file order
df['seq_idx'] = df.index  # Add explicit seq_idx column for aggregation

# Estimate sampling rate from DT if available (more reliable than timestamp diffs with wraps)
if 'dr_DT' in df.columns:
    dt_median = df['dr_DT'].median()
    if pd.isna(dt_median) or dt_median <= 0:
        sampling_rate = 100  # Default
    else:
        sampling_rate = 1 / dt_median
else:
    # Fallback to timestamp diffs, ignoring wraps (assume small deltas)
    df[COL_TIMESTAMP] = df[COL_TIMESTAMP] / 1000.0  # Convert ms to s for analysis
    dt_median = df[COL_TIMESTAMP].diff().median()
    if pd.isna(dt_median) or dt_median <= 0:
        sampling_rate = 100
    else:
        sampling_rate = 1 / dt_median
print(f"Estimated sampling rate: {sampling_rate:.1f} Hz (dt={dt_median*1000 if 'dr_DT' not in df.columns else dt_median*1000:.1f} ms)")

# Identify mark_data events and assign sequential counts (1-based, based on ORIGINAL file sequence)
mark_mask = df[COL_MARK_DATA] == 1
df['mark_count'] = np.nan
if mark_mask.sum() > 0:
    mark_indices = np.where(mark_mask)[0]  # Indices in original order
    df.loc[mark_indices, 'mark_count'] = np.arange(1, len(mark_indices) + 1)
    print(f"Found {len(mark_indices)} mark_data events (counts 1 to {len(mark_indices)}, assigned in file sequence order).")

# Compute tilt angle θ (degrees) using ax_raw, az_raw (in original order)
df['theta'] = np.degrees(np.arctan2(df[COL_AX], df[COL_AZ]))

# Smooth θ to isolate steady tilts (ignore transients)
if ROLLING_WINDOW > 1:
    df['theta_smooth'] = df['theta'].rolling(window=ROLLING_WINDOW, center=True).mean()
elif USE_SAVGOL:
    window_length = min(51, len(df) // 2 * 2 + 1)  # Odd, <= len(df)
    df['theta_smooth'] = savgol_filter(df['theta'], window_length=window_length, polyorder=3)
else:
    df['theta_smooth'] = df['theta']  # Raw

df['abs_theta'] = np.abs(df['theta_smooth'])  # Steepness

# Find hill segments: contiguous regions > MIN_HILL_STEEPNESS (in original sequence)
df['is_hill'] = df['abs_theta'] > MIN_HILL_STEEPNESS
df['segment_id'] = (df['is_hill'] != df['is_hill'].shift()).cumsum()  # Groups contiguous in file order

# Aggregate segments (preserves original sequence)
hill_segments = df[df['is_hill']].groupby('segment_id').agg({
    'seq_idx': ['first', 'last', 'count'],  # Use seq_idx column for start/end (sequence proxy)
    COL_TIMESTAMP: ['first', 'last'],  # Timestamps for output (may wrap)
    'abs_theta': ['max', 'mean'],
    COL_LABEL: ['mean']  # Avg label during hill (e.g., braking fraction)
}).round(2)

hill_segments['duration'] = (hill_segments[(COL_TIMESTAMP, 'last')] - hill_segments[(COL_TIMESTAMP, 'first')]).round(2)
hill_segments['valid'] = hill_segments['duration'] >= MIN_SEGMENT_DURATION
hill_segments = hill_segments[hill_segments['valid']].drop('valid', axis=1)

# Flatten column names (use row index for sequence, timestamp for display)
hill_segments.columns = ['seq_start_idx', 'seq_end_idx', 'num_samples', 'start_time', 'end_time', 'max_steepness', 'avg_steepness', 'avg_label', 'duration']
hill_segments = hill_segments.sort_values('max_steepness', ascending=False)

# For each hill, find nearest previous mark_data (based on sequence index, not timestamp)
if mark_mask.sum() > 0:
    marks_df = df[mark_mask][['mark_count', 'seq_idx']].copy()  # seq_idx = original row seq
    marks_df = marks_df.sort_values('seq_idx').reset_index(drop=True)  # Ensure seq order
    
    def find_nearest_prev_mark(seq_start_idx):
        prev_marks = marks_df[marks_df['seq_idx'] <= seq_start_idx]
        if prev_marks.empty:
            return np.nan, np.nan  # No previous mark
        nearest = prev_marks.iloc[-1]  # Last (most recent in seq) before start
        return nearest['mark_count'], nearest['seq_idx']
    
    hill_segments[['nearest_prev_mark_count', 'nearest_prev_mark_seq_idx']] = hill_segments['seq_start_idx'].apply(
        lambda idx: pd.Series(find_nearest_prev_mark(idx))
    )
else:
    hill_segments['nearest_prev_mark_count'] = np.nan
    hill_segments['nearest_prev_mark_seq_idx'] = np.nan

# Output to text file (with UTF-8 encoding to handle θ)
with open(OUTPUT_FILE, 'w', encoding='utf-8') as f:
    f.write("Steepest Hills Analysis (from DataRecord CSV)\n")
    f.write("Note: Sequence based on file order; timestamps may wrap but don't affect counts/segments.\n")
    f.write("=" * 60 + "\n\n")
    if len(hill_segments) == 0:
        f.write("No hills detected above threshold. Try lowering MIN_HILL_STEEPNESS or check data.\n")
    else:
        header = f"Top {TOP_N_HILLS} Steepest Hills (by max |theta|, in file sequence):"
        f.write(header + "\n")
        header_row = f"{'Rank':<4} {'Seq Start':<10} {'Seq End':<8} {'Start (s)':<10} {'End (s)':<10} {'Max °':<8} {'Avg °':<8} {'Duration (s)':<12} {'Avg Label':<10} {'Prev Mark #':<12} {'Prev Seq':<9}"
        f.write(header_row + "\n")
        f.write("-" * 120 + "\n")
        for rank, row in enumerate(hill_segments.head(TOP_N_HILLS).itertuples(index=False), 1):
            prev_mark_str = f"{int(row.nearest_prev_mark_count)}" if not pd.isna(row.nearest_prev_mark_count) else "None"
            prev_seq_str = f"{int(row.nearest_prev_mark_seq_idx)}" if not pd.isna(row.nearest_prev_mark_seq_idx) else "N/A"
            line = f"{rank:<4} {row.seq_start_idx:<10.0f} {row.seq_end_idx:<8.0f} {row.start_time:<10.2f} {row.end_time:<10.2f} {row.max_steepness:<8.2f} {row.avg_steepness:<8.2f} {row.duration:<12.2f} {row.avg_label:<10.2f} {prev_mark_str:<12} {prev_seq_str:<9}"
            f.write(line + "\n")
        summary = f"\nFull summary: {len(hill_segments)} hills detected (total rows processed: {len(df)})."
        f.write(summary + "\n")

print(f"Summary written to {OUTPUT_FILE}")

# Also save CSV summary for Excel if needed
csv_out = OUTPUT_FILE.replace('.txt', '_summary.csv')
hill_segments.to_csv(csv_out, index=False)
print(f"CSV summary saved to {csv_out}")

# Plot: θ over time (using timestamps; note wraps may show as jumps, but sequence is preserved)
plt.figure(figsize=(12, 6))
plt.plot(df[COL_TIMESTAMP], df['theta_smooth'], label='Smoothed Tilt (theta)', color='blue', alpha=0.7)

if len(hill_segments) > 0:
    top_hills = hill_segments.head(TOP_N_HILLS)
    for idx, row in top_hills.iterrows():
        # Use timestamps for shading (even with wraps, it's fine for viz)
        plt.axvspan(row['start_time'], row['end_time'], alpha=0.3, color='red', 
                    label='Hill' if idx == 0 else "")
        # Mark peak (find in original df slice by seq indices)
        seq_mask = (df['seq_idx'] >= row['seq_start_idx']) & (df['seq_idx'] <= row['seq_end_idx'])
        if seq_mask.sum() > 0:
            peak_idx = df.loc[seq_mask, 'abs_theta'].idxmax()
            if pd.notna(peak_idx):
                peak_time = df.loc[peak_idx, COL_TIMESTAMP]
                peak_theta = df.loc[peak_idx, 'theta_smooth']
                plt.annotate(f"{row['max_steepness']:.1f}°", (peak_time, peak_theta), 
                             xytext=(5, 5), textcoords='offset points', fontsize=8)

plt.xlabel('Timestamp (s) [Note: wraps may cause apparent jumps]')
plt.ylabel('Tilt Angle θ (degrees)')
plt.title('Hill Detection: Steepest Tilts Over Time (File Sequence)')
plt.legend()
plt.grid(True)
plot_file = OUTPUT_FILE.replace('.txt', '_plot.png')
plt.savefig(plot_file, dpi=150, bbox_inches='tight')
plt.show()
print(f"Plot saved as {plot_file}")