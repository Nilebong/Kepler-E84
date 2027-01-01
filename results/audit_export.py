"""Read saved DEEPCRAFT prediction rows and check cross-session duplication. No training or on-board inference."""
from pathlib import Path
from collections import Counter,defaultdict
import hashlib, csv, sys, json, wave
base=Path(sys.argv[1])
model='conv2d-medium-balanced-0'
root=base/'GlassBreakDetection'/'Models'/model/'predictions'/'sessions'
labels=['drone','safe_ambient','water','unlabeled']
groups=defaultdict(list)
out={}
for split in ['train','val','test']:
    counts=Counter()
    sessions={}
    by_session={}
    for session in sorted(root.iterdir()):
        name=session.name
        if ('val' if name.endswith('_val') else 'test' if name.endswith('_test') else 'train')!=split: continue
        rows=Counter()
        f,=session.rglob('*.tf.cm')
        with f.open(encoding='utf-8-sig') as data:
            for row in csv.DictReader(data):
                rows[row['Actual'],row['Predicted']]+=1
        assert all(a in labels and b in labels for a,b in rows), rows
        counts.update(rows)
        by_session[name]={a+' to '+b:v for (a,b),v in rows.items()}
        wav=base/'DataCollectionObjectDetection'/name/'Microphone-Data.wav'
        if wav.exists():
            with wave.open(str(wav),'rb') as w:
                samples=w.readframes(w.getnframes())
                key=hashlib.sha256(samples).hexdigest()
                groups[key].append(name)
                sessions[name]=[sum(rows.values()),round(w.getnframes()/w.getframerate(),3),w.getframerate(),key[:12]]
        else: sessions[name]=[sum(rows.values()),'missing WAV']
    assert len(sessions)==4
    mat=[[counts[a,b] for b in labels] for a in labels]
    n=sum(counts.values())
    hit=sum(counts[a,a] for a in labels)
    out[split]=dict(sessions=sessions,by_session=by_session,actual_rows_predicted_columns=labels,matrix=mat,windows=n,correct=hit,accuracy=round(100*hit/n,3))
out['identical_audio_samples']=[names for names in groups.values() if len(names)>1]
print(json.dumps(out,indent=2))

