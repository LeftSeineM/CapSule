from pathlib import Path
exec(Path(__file__).with_name('check85.py').read_text().split("try:\n save")[0])
try:
 assert run('hostname')[0].strip()==b'xr-ex001-85'
 data,rc=run(sys.stdin.read());print(data.decode(errors='replace'))
finally:t.close()
