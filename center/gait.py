"""Portable phase controller. All drive positions are radians from calibrated zero."""
import math

def parameters(robot):
    fields={
        'hz':('Frequency',0.3,2.5,0.05,'Hz'),
        'stride':('Stride',0.1,1.0,0.01,''),
        'phase':('Phase offset',0.2,0.8,0.01,'cycles'),
        'bias':('Pitch trim',-0.4,0.4,0.01,''),
        'lift':('Lift',-0.9,0.9,0.01,''),
        'dwell':('Stance dwell',-0.7,0.7,0.01,''),
        'steer':('Steer gain',0.1,1.0,0.01,'')}
    if robot=='fb':
        fields.update(roll=('Roll',-0.85,0.85,0.01,''),lead=('Roll lead',-0.5,0.5,0.01,'cycles'))
    return {k:dict(zip(('label','min','max','step','unit'),v)) for k,v in fields.items()}

def presets(robot,revision):
    base=dict(hz=1.4,stride=.54,phase=.5,bias=-.30,lift=-.36,dwell=-.22,steer=.65)
    if robot=='fb':base.update(hz=1.15,stride=.55,roll=-.31,lead=.22,lift=.26,bias=-.13)
    def gait(name,kind='walk',**kwargs):
        return dict(name=name,robot=robot,revision=revision,kind=kind,params={**base,**kwargs})
    return [gait('Alternating stride'),gait('Short steps',hz=1.05,stride=.31,dwell=.38),
        gait('Long stride',hz=.95,stride=.81,lift=.21),
        gait('Quick steps','fast',hz=1.9,stride=.47,dwell=-.22),
        gait('Differential turn','turn',steer=.95,phase=.43),
        gait('Paired push-off','jump',hz=.68,stride=.8,lift=.85),
        gait('Rock in place','rock',hz=.7,stride=.48)]

def features(t,forward,turn):
    a=math.tau*t
    return [1.,math.cos(a),math.sin(a),math.cos(2*a),math.sin(2*a),forward,turn,
            forward*math.sin(a),turn*math.sin(a),turn*math.cos(a)]

def targets(profile,gait,t,command):
    p=gait['params'];fb=profile['id']=='fb'
    f=max(-1.,min(1.,float(command['forward'])))
    turn=max(-1.,min(1.,float(command['turn'])))
    phase=t*p['hz']
    amp=max(abs(f),abs(turn))
    out=[]
    for i,side in enumerate((1,-1)):
        a=math.tau*(phase+i*p['phase'])
        v=max(-1.,min(1.,f*(1-abs(turn)*.6)+side*turn*p['steer']))
        x=math.sin(a+p['dwell']*math.sin(a))
        lift=p['lift']*abs(v)*math.cos(a)
        stride=p['stride']*v*x
        bias=p['bias']*amp
        if gait['kind']=='jump':
            u=phase%1.
            # Smooth preload, paired extension and landing recovery.
            v0=.5-.5*math.cos(math.tau*min(1.,u/.72))
            v1=.5-.5*math.cos(math.tau*max(0.,min(1.,(u-.43)/.24)))
            lift=amp*p['stride']*(v0-v1*1.4)
            stride=0
            out.extend([0.,lift,-lift] if fb else [lift])
        elif fb:
            sway=p['roll']*amp*math.sin(math.tau*(phase+p['lead']))
            out.extend([sway,stride+.15*lift,bias+.26*lift-.18*stride])
        else:
            out.append(p['bias']*v+stride+lift*math.sin(a)+p['dwell']*.3*abs(v)*math.cos(2*a))
    if gait.get('policy'):
        feat=features(phase,f,turn)
        out=[u+amp*.32*math.tanh(sum(x*y for x,y in zip(feat,w))) for u,w in zip(out,gait['policy'])]
    return [max(d['min'],min(u*min(d['max'],-d['min']),d['max'])) for d,u in zip(profile['drives'],out)]
