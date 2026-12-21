from pathlib import Path
s=Path('fit85.py').read_text().replace('033013','034038').replace('fit85.jpg','post85.jpg').replace('fit85.json','post85.json').replace('tips85.json','posttips85.json').replace('[260,390]','[266,375]').replace('[1030,395]','[1005,373]')
exec(s)
