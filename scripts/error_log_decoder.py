import sys
import re
import argparse
import struct
from pathlib import Path
from collections import namedtuple




REPO_ROOT = Path(__file__).resolve().parents[1]
DEF_DIR = REPO_ROOT / "src" / "application" / "logger" / "log_dictionary"


COMMENTS = r'^(?:\s*/\*.*?\*/)*\s*'   # To account for /* ... */ comments before an entry
ERROR_PATTERN = re.compile(COMMENTS + r'ERROR\(\s*(\w+)\s*,\s*(0[xX][0-9a-fA-F]+|\d+)\s*,\s*(\d+)\s*,\s*"(.*)"\s*\)')
FILE_PATTERN = re.compile(COMMENTS + r'FILE_ID\(\s*(\w+)\s*,\s*(0[xX][0-9a-fA-F]+|\d+)\s*,\s*"(.*)"\s*\)')
TASK_PATTERN = re.compile(COMMENTS + r'TASK_ID\(\s*(\w+)\s*,\s*(0[xX][0-9a-fA-F]+|\d+)\s*,\s*"(.*)"\s*\)')


# Matches "%%" or one printf placeholder, plac_type is the conversion letter (None for "%%")
PLACEHOLDER = re.compile(r'%(?:%|[-+ #0]*\d*(?:\.\d*)?(?:hh|h|ll|l|L)?(?P<plac_type>[diuoxXcfFeEgG]))')


# Matches a placeholder's length modifier (h, hh, l, ll, L) so it can be stripped, since Python's
# % rejects hh and ll. Group 1 is everything before the modifier, group 2 is the conversion letter
LENGTH_MODIFIER = re.compile(r'%%|(%[-+ #0]*\d*(?:\.\d*)?)(?:hh|h|ll|l|L)([diuoxXcfFeEgG])')


# Conversion letters grouped by how the 4-byte arg is decoded
unsigned_plac = "uxXoc"
signed_plac = "di"
float_plac = "fFgGeE"


# Named tuple for error dictionary
Error = namedtuple("Error", ["num_args", "message"])


# Byte size of each log / buffer flush
ERR_LOG_SIZE = 32
ERR_CHUNK_SIZE = 32768
ERR_LOG_NUM_RECORDS = ERR_CHUNK_SIZE // ERR_LOG_SIZE
# Irrelevant bytes
ERR_STARTING_OFFSET = 10
ERR_ENDING_OFFSET = 2




def get_error_dict(args):
   error_info = {}


   with open(args.errors_def, 'r', encoding='utf-8') as file:
       for line in file:
           # Entries split across multiple lines are not matched
           m = ERROR_PATTERN.match(line)
           if m is None:
               continue


           # enum_name is not used, only the ID and the entry's text are needed
           enum_name, error_id, num_args, message = m.groups()
           error_info[int(error_id, 0)] = Error(int(num_args), message)


   return error_info




def get_file_dict(args):
   file_info = {}
 
   with open(args.files_def, 'r', encoding='utf-8') as file:
       for line in file:
           m = FILE_PATTERN.match(line)
           if m is None:
               continue


           # enum_name is not used, only the ID and the filepath are needed
           enum_name, file_id, path = m.groups()
           file_info[int(file_id, 0)] = path


   return file_info




def get_task_dict(args):
   task_info = {}
 
   with open(args.tasks_def, 'r', encoding='utf-8') as file:
       for line in file:
           m = TASK_PATTERN.match(line)
           if m is None:
               continue


           # enum_name is not used, only the ID and the task name are needed
           enum_name, task_id, task_name = m.groups()
           task_info[int(task_id, 0)] = task_name


   return task_info




def read_err_file(args, error_dict, file_dict, task_dict):
   lines = []
   with open(args.logs_err, "rb") as file:


       # Read one 32768-byte chunk at a time until end of file
       for data in iter(lambda: file.read(ERR_CHUNK_SIZE), b""):


           # If partial record encountered, print warning
           # and decode without offsetting the end of the chunk, which may contain a partial record
           if (len(data) < ERR_CHUNK_SIZE):
               print(f"WARN: Incomplete chunk read from {args.logs_err}, only {len(data)} bytes instead of {ERR_CHUNK_SIZE}.", file=sys.stderr)
               print(f"Skipping the partial record.", file=sys.stderr)
               data = data[ERR_STARTING_OFFSET:]
           else:
               # Store data relevant to error logs in bytes object
               data = data[ERR_STARTING_OFFSET:ERR_CHUNK_SIZE - ERR_ENDING_OFFSET]


           # Read one 32-byte record at a time until end of 32768-byte chunk
           for i in range(0, len(data) - ERR_LOG_SIZE + 1, ERR_LOG_SIZE):
               record = data[i:i + ERR_LOG_SIZE]


               line = translate_log(record, error_dict, file_dict, task_dict)
               if line is not None:
                   lines.append(line)


   return lines




# Returns None for records to skip, or a placeholder string if the error ID isn't in the def file
def translate_log(chunk, error_dict, file_dict, task_dict):
   # Fields are little-endian, in the order of log_error_msg_t in log.c
   timestamp = int.from_bytes(chunk[0:4], byteorder="little")
   error_id = int.from_bytes(chunk[4:6], byteorder="little")


   # Skip empty (zero-filled) records before looking anything up
   # A partially filled buffer is flushed in full, meaning log_reset_buffer() zeroes the unused slots
   if (error_id == 0):
       return None


   error_tuple = error_dict.get(error_id, "unknown")
   if (error_tuple == "unknown"):
           print(f"Unknown error ID: {error_id}", file=sys.stderr)
           return f"Timestamp: {timestamp}, Unknown error ID {error_id} (0x{error_id:04X}), no message found."
   # num_args is not used, the message's placeholders decide how many slots get decoded
   num_args = error_tuple.num_args
   message = error_tuple.message


   task_id = int.from_bytes(chunk[6:7], byteorder="little")
   task_name = task_dict.get(task_id, "unknown")
   if (task_name == "unknown" and task_id != 0):
       print(f"Unknown task ID: {task_id}", file=sys.stderr)


   file_id = int.from_bytes(chunk[7:8], byteorder="little")
   filepath = file_dict.get(file_id, "unknown")
   if (filepath == "unknown" and file_id != 0):
       print(f"Unknown file ID: {file_id}", file=sys.stderr)


   # Task ID 0 is reserved for LOG_TASK_ERROR, so keep the record and label it
   # File ID 0 is not in log_files.def, so skip the record as invalid
   if (task_id == 0):
       task_name = "LOG_TASK_ERROR"
   if (file_id == 0):
           return None
  
   line_num = int.from_bytes(chunk[8:10], byteorder="little")
   counter = int.from_bytes(chunk[10:12], byteorder="little")
   binary_args = [chunk[12:16], chunk[16:20], chunk[20:24], chunk[24:28], chunk[28:32]]


   msg_with_args = insert_args(message, binary_args)


   # Timestamp: Error message occurred X times, TASK: task, FILE: filepath, LINE: line
   formatted_msg = f"{timestamp}: {msg_with_args} occurred {counter} times, TASK: {task_name}, FILE: {filepath}, LINE: {line_num}."


   return formatted_msg




# Each placeholder uses the next 4-byte slot, so %f/%lf/%g are read as float32 and ll args as 4 bytes
def insert_args(message, binary_args):
   decoded_args = []
   i = 0
   matches = PLACEHOLDER.finditer(message)
  
   # Match placeholders in order, each one uses the next payload slot
   for m in matches:
       arg_type = m.group('plac_type')
       if (arg_type is None): continue # "%%" is a literal percent and uses no slot


       if (arg_type in unsigned_plac):
           decoded_args.append(int.from_bytes(binary_args[i], byteorder="little"))
       elif (arg_type in signed_plac):
           decoded_args.append(int.from_bytes(binary_args[i], byteorder="little", signed=True))
       elif (arg_type in float_plac):
           # '<f' = little-endian float32
           decoded_args.append(struct.unpack('<f', binary_args[i])[0])
       i += 1
      
   # Strip C length modifiers (e.g. %hhd -> %d, %lu -> %u) so Python can format the message
   # Escaped %% sequences are matched first and left untouched
   py_message = LENGTH_MODIFIER.sub(
       lambda m: m.group(0) if m.group(1) is None else m.group(1) + m.group(2), message)
   msg_with_args = py_message % tuple(decoded_args)


   return msg_with_args




def main():
   parser = argparse.ArgumentParser(description='Decode error log file using def files.')
 
   parser.add_argument(
       'logs_err',
       type=Path,
       help='Path to the binary log file'
   )
   parser.add_argument(
       '--errors_def',
       type=Path,
       default=DEF_DIR / "log_errors.def",
       help='Path to the error def file'
   )
   parser.add_argument(
       '--files_def',
       type=Path,
       default=DEF_DIR / "log_files.def",
       help='Path to the filepath def file'
   )
   parser.add_argument(
       '--tasks_def',
       type=Path,
       default=DEF_DIR / "log_tasks.def",
       help='Path to the task def file'
   )
 
   args = parser.parse_args()




   for label, path in (("log .err file", args.logs_err),
                       ("errors def file", args.errors_def),
                       ("files def file", args.files_def),
                       ("tasks def file", args.tasks_def)):
       if not path.is_file():
           parser.error(f"{label} not found: {path}")




   error_dict = get_error_dict(args)
   file_dict = get_file_dict(args)
   task_dict = get_task_dict(args)
 
   lines = read_err_file(args, error_dict, file_dict, task_dict)


   # Written to the current working directory
   with open('decoded_error_logs.txt', 'w', encoding='utf-8') as f:
       for line in lines:
           f.write(line + "\n")




# Run script
if __name__ == '__main__':
   main()

