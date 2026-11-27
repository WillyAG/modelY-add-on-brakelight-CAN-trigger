import pandas as pd
import numpy as np
from sklearn.model_selection import train_test_split
from sklearn.linear_model import LinearRegression

df = pd.read_csv(r'D:\Projects\data.csv', names=[
    'mark', 'tesla_brakelight', 'is_stable', 'TA_diff', 'ax', 'ay', 'az',
    'gx', 'gy', 'gz', 'acc_pitch_mean', 'timestamp', 'DT', 'dr_label', 'mark_event'],
    skipinitialspace=True, engine='python', on_bad_lines='skip')
df['gx'] *= np.pi / 180.0; df['gy'] *= np.pi / 180.0; df['gz'] *= np.pi / 180.0
df['acc_pitch_mean'] *= np.pi / 180.0
braking = df[df['dr_label'] != 0.0]
non_braking = df[df['dr_label'] == 0.0].sample(frac=0.2, random_state=42)
filtered_df = pd.concat([braking, non_braking])
X = filtered_df[['ax', 'ay', 'az', 'gx', 'gy', 'gz', 'acc_pitch_mean', 'TA_diff']].values
y = filtered_df['dr_label'].values
X_train, X_test, y_train, y_test = train_test_split(X, y, test_size=0.2, random_state=42)
model = LinearRegression()
model.fit(X_train, y_train)

# Format weights and bias for Arduino
print("const double ", end="")
for i, w in enumerate(model.coef_, 1):
    print(f"w{i} = {w:.8f}", end=", " if i < len(model.coef_) else "")
print(f", b = {model.intercept_:.8f};")

# Optionally save to file in the same format
#with open('perceptron_weights.txt', 'w') as f:
#    f.write("const double ")
#    for i, w in enumerate(model.coef_, 1):
#        f.write(f"w{i} = {w:.8f}")
#        f.write(", " if i < len(model.coef_) else "")
#    f.write(f", b = {model.intercept_:.8f};")