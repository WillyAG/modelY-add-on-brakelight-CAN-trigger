
import struct
import pandas as pd

def read_marked_file(filename):
    records = []
    
    try:
        with open(filename, 'rb') as file:
            # Read mark_index (uint32_t, 4 bytes)
            mark_index_data = file.read(4)
            if not mark_index_data:
                print("Error: File is empty.")
                return []
            
            mark_index = struct.unpack('<I', mark_index_data)[0]
            if mark_index > 100:
                print(f"Error: mark_index ({mark_index}) exceeds maximum of 100.")
                return []
            
            print(f"mark_index: {mark_index}")
            
            # Read mark_positions array (mark_index * uint32_t)
            for i in range(mark_index):
                pos_data = file.read(4)
                if len(pos_data) != 4:
                    print(f"Error: Incomplete data for mark_positions[{i}]")
                    return records
                
                position = struct.unpack('<I', pos_data)[0]
                record_dict = {
                    'index': i,
                    'position': position
                }
                records.append(record_dict)
                
            # Check for extra data
            remaining = file.read()
            if remaining:
                print(f"Warning: Extra data found after reading {mark_index} positions.")
                
    except FileNotFoundError:
        print(f"Error: File '{filename}' not found.")
        return []
    except Exception as e:
        print(f"Error reading file: {e}")
        return []

    return records

def display_records(records):
    if not records:
        print("No marked positions to display.")
        return
    df = pd.DataFrame(records)
    print("\nMarked Positions:")
    print(df.to_string(index=False))

def main():
    filename = r"D:\Projects\marked.bin"  # Adjust path if needed
    records = read_marked_file(filename)
    display_records(records)

if __name__ == "__main__":
    main()