import struct
import pandas as pd

def read_data_record(filename):
    # Try 4-byte doubles (Arduino Uno, etc.)
    record_format = '<??fffffff4sL'  # 1+1+4*7+4+4 = 34 bytes
    # Alternative for 8-byte doubles (e.g., ESP32): '<??ddddddd4sL' (1+1+8*7+4+4 = 66 bytes)
    # record_format = '<??ddddddd4sL'
    record_size = struct.calcsize(record_format)
    print(f"Expected record size: {record_size} bytes")

    records = []
    
    try:
        with open(filename, 'rb') as file:
            file.seek(0, 2)  # Go to end
            file_size = file.tell()
            file.seek(0)  # Rewind
            print(f"File size: {file_size} bytes")
            if file_size % record_size != 0:
                print(f"Warning: File size ({file_size}) is not a multiple of record size ({record_size})")

            record_count = 0
            while True:
                data = file.read(record_size)
                if not data:
                    break
                if len(data) != record_size:
                    print(f"Warning: Incomplete record read ({len(data)} bytes)")
                    break
                
                try:
                    # Debug: Try unpacking with 'I' instead of '4s' to see the raw value
                    debug_format = record_format.replace('4s', 'I')
                    debug_record = struct.unpack(debug_format, data)
                    print(f"Debug record {record_count}: {debug_record}")
                    
                    # Normal unpacking
                    record = struct.unpack(record_format, data)
                    record_dict = {
                        'mark_data': record[0],
                        'brake_real': record[1],
                        'ax': record[2],
                        'ay': record[3],
                        'az': record[4],
                        'gx': record[5],
                        'gy': record[6],
                        'gz': record[7],
                        'DT': record[8],
                        'mark_event': record[9].decode('utf-8', errors='replace').rstrip('\x00'),
                        'timestamp': record[10]
                    }
                    records.append(record_dict)
                except struct.error as e:
                    print(f"Struct unpack error at record {record_count}: {e}")
                    break
                except AttributeError as e:
                    print(f"Decode error at record {record_count}: {e}")
                    print(f"Raw 'mark_event' value: {debug_record[9]} (type: {type(debug_record[9])})")
                    break
                record_count += 1
                
    except FileNotFoundError:
        print(f"Error: File '{filename}' not found.")
        return []
    except Exception as e:
        print(f"Error reading file: {e}")
        return []

    return records

def display_records(records):
    if not records:
        print("No records to display.")
        return
    df = pd.DataFrame(records)
    print("\nData Records:")
    print(df.to_string(index=True))

def main():
    filename = r"D:\Projects\data.bin"
    records = read_data_record(filename)
    display_records(records)

if __name__ == "__main__":
    main()