import csv, math, sys, json
from pathlib import Path
SCENARIOS = {'A_Normal':1693.71,'B_Hill_Load_LowGrip':2000.,'C_TorqueFault_Delay':1693.71,'D_Demag15':1693.71}
def validate(folder, limit=4):
    result=[]
    for name,mass in list(SCENARIOS.items())[:limit]:
        path=Path(folder)/('V75_NissanLeaf2020_'+name+'.csv')
        with path.open(newline='',encoding='utf-8-sig') as f:
            reader=csv.DictReader(f); assert len(reader.fieldnames)==52, name
            rows=[{k:float(v) for k,v in row.items()} for row in reader]
        assert len(rows)==24001 and abs(rows[0]['time_s'])<1e-8 and abs(rows[-1]['time_s']-24)<1e-8, name
        assert all(math.isfinite(v) for r in rows for v in r.values()), name
        assert all(abs(r['time_s']-i*.001)<1e-7 for i,r in enumerate(rows)), name
        balance=max(abs(r['FzfDynamic_N']+r['FzrDynamic_N']-mass*9.81) for r in rows)
        grip=max(r['frontGripUtil'] for r in rows)
        assert balance<.01 and grip<=1.000001, name
        assert all(abs(r['frontFxActual_N'])<=r['frontLongGripCapacity_N']+1e-5 for r in rows), name
        if name.startswith('C_'): assert min(r['torqueCapacity'] for r in rows)<1, name
        if name.startswith('D_'): assert abs(rows[-1]['demagRatio']-.85)<1e-8, name
        result.append({'scenario':name,'samples':len(rows),'rmse_m':math.sqrt(sum(r['lateralError_m']**2 for r in rows)/len(rows)),'max_grip':grip,'load_balance_error_N':balance,'status':'PASS'})
        print(name, 'PASS', flush=True)
    return result
if __name__=='__main__':
    print(json.dumps(validate(sys.argv[1]),indent=2))
