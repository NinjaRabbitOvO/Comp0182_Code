from pathlib import Path
import lzma, shutil
for p in (Path(__file__).resolve().parent/'Additional').rglob('*.xz'):
    dest=p.with_suffix('')
    if not dest.exists():
        with lzma.open(p,'rb') as source,dest.open('xb') as target:
            shutil.copyfileobj(source,target)
