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
unsigned_plac = "uxXo"
signed_plac = "di"
float_plac = "fFgGeE"
char_plac = "c"


# Named tuple for error dictionary
Error = namedtuple("Error", ["num_args", "message"])


# Byte size of each log / read
ERR_LOG_SIZE = 32
ERR_PAYLOAD_SIZE = 8180
ERR_READ_SIZE = ERR_PAYLOAD_SIZE // ERR_LOG_SIZE * ERR_LOG_SIZE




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


       # Read records from the extracted payload until end of file
       for data in iter(lambda: file.read(ERR_READ_SIZE), b""):
           remainder = len(data) % ERR_LOG_SIZE
           if remainder:
               print(f"WARN: Incomplete record in {args.logs_err}, skipping "
                     f"{remainder} trailing byte(s).", file=sys.stderr)
               data = data[:-remainder]

           for i in range(0, len(data), ERR_LOG_SIZE):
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


   # Skip only fully empty (all 32 bytes zero) records before looking anything up
   # A partially filled buffer is flushed in full, meaning log_reset_buffer() zeroes the unused slots
   if (chunk == bytes(ERR_LOG_SIZE)):
       return None


   error_tuple = error_dict.get(error_id, "unknown")
   if (error_tuple == "unknown"):
           print(f"Unknown error ID: {error_id}", file=sys.stderr)
           error_tuple = Error(0, None)  # no message, the raw args are printed instead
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
   # File ID 0 is reserved for LOG_FILES_ERROR, so keep the record and label it
   if (task_id == 0):
       task_name = "LOG_TASK_ERROR"
   if (file_id == 0):
           filepath = "LOG_FILES_ERROR"
  
   line_num = int.from_bytes(chunk[8:10], byteorder="little")
   counter = int.from_bytes(chunk[10:12], byteorder="little")
   binary_args = [chunk[12:16], chunk[16:20], chunk[20:24], chunk[24:28], chunk[28:32]]


   if (message is None):
       msg_with_args = f"Unknown error ID 0x{error_id:04X}, raw args: {format_raw_args(binary_args)}"
   else:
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
       if (i >= len(binary_args)): break # more placeholders than slots, formatting below fails


       if (arg_type in unsigned_plac):
           decoded_args.append(int.from_bytes(binary_args[i], byteorder="little"))
       elif (arg_type in signed_plac):
           decoded_args.append(int.from_bytes(binary_args[i], byteorder="little", signed=True))
       elif (arg_type in float_plac):
           # '<f' = little-endian float32
           decoded_args.append(struct.unpack('<f', binary_args[i])[0])
       elif (arg_type in char_plac):
           # A char is stored as a uint32 slot, the low byte is the character. Control characters
           # are shown as their Unicode symbol (e.g. 0x00 -> ␀) so they stay visible in the text
           byte = binary_args[i][0]
           decoded_args.append(chr(0x2400 + byte) if byte < 0x20 else "␡" if byte == 0x7F else chr(byte))
       i += 1
      
   # Strip C length modifiers (e.g. %hhd -> %d, %lu -> %u) so Python can format the message
   # Escaped %% sequences are matched first and left untouched
   py_message = LENGTH_MODIFIER.sub(
       lambda m: m.group(0) if m.group(1) is None else m.group(1) + m.group(2), message)
   try:
       msg_with_args = py_message % tuple(decoded_args)
   except (TypeError, ValueError):
       # Bad def entry (e.g. %s or more than 5 placeholders), error_get_def.py rejects these
       msg_with_args = f"{message} <could not format, raw args: {format_raw_args(binary_args)}>"


   return msg_with_args




# Shows each 4-byte arg slot as hex, for records whose message can't be filled in
def format_raw_args(binary_args):
   return "[" + ", ".join(f"0x{int.from_bytes(arg, byteorder='little'):08X}" for arg in binary_args) + "]"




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

