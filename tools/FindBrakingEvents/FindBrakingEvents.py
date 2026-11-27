import pandas as pd
df = pd.read_csv(r'D:\Projects\data.csv', names=[
    'mark', 'tesla_brakelight', 'is_stable', 'TA_diff', 'ax', 'ay', 'az',
    'gx', 'gy', 'gz', 'acc_pitch_mean', 'timestamp', 'DT', 'dr_label', 'mark_event'],
    skipinitialspace=True, engine='python', on_bad_lines='skip')
print("Rows:", len(df))
print("Columns:", df.columns.tolist())
print("Braking rows:", len(df[df['dr_label'] != 0.0]))
print(df[df['dr_label'] != 0.0][['ax', 'TA_diff', 'acc_pitch_mean', 'dr_label', 'mark_event']].head())
print("First 5 rows:\n", df.head())