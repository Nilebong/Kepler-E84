from pathlib import Path
import subprocess, csv, tempfile, shutil

repo_root = Path(__file__).resolve().parents[1]
if shutil.which('gcc'):
    exe = Path(tempfile.gettempdir()) / 'kepler_gate.exe'
    subprocess.run([
        'gcc', '-std=c11', '-Wall', '-Wextra', '-Werror',
        f'-I{repo_root / "proj_cm55"}',
        str(repo_root / 'tests' / 'test_audio_gate.c'),
        '-lm', '-o', str(exe)
    ], check=True)
    cmd = [str(exe)]
elif shutil.which('wsl'):
    wsl_root = '/mnt/' + repo_root.drive[0].lower() + repo_root.as_posix()[2:]
    subprocess.run([
        'wsl', 'gcc', '-std=c11', '-Wall', '-Wextra', '-Werror',
        f'-I{wsl_root}/proj_cm55',
        f'{wsl_root}/tests/test_audio_gate.c',
        '-lm', '-o', '/tmp/kepler_gate'
    ], check=True)
    cmd = ['wsl', '/tmp/kepler_gate']
else:
    cmd = [str(Path(tempfile.gettempdir()) / 'kepler_gate.exe')]

labels = {'safe_ambient': 1, 'drone': 2, 'water': 3}
for split in ('val', 'test'):
    files = sorted(Path('E:/deppcraft/GlassBreakDetection/Models/conv2d-small-subavg-winner/predictions/sessions').glob('*_' + split + '/**/*.tf.cm'))
    assert len(files) == 4
    for f in files:
        with f.open() as fp:
            data = ''.join(f"{round(1000*float(r['Start']))} {labels[r['Predicted']]}\n" for r in csv.DictReader(fp))
        name = f.parents[1].name
        result = subprocess.run(cmd, input=data, text=True, capture_output=True, check=True).stdout.strip()
        print(name, result or 'quiet')
        assert result == ('' if name.startswith('safe') else '1000 ' + str(labels[name.split('_')[0]]))
