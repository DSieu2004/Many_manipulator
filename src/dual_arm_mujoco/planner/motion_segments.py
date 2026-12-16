"""Join already planned segments into one timed 12-joint controller goal."""
import numpy as np


def join_segments(segments):
    times=[];positions=[];offset=0.
    for t,q in segments:
        t=np.asarray(t,dtype=float);q=np.asarray(q,dtype=float)
        if len(t)!=len(q) or len(t)<2 or t[0]!=0 or np.any(np.diff(t)<=0):
            raise ValueError('Every motion segment needs increasing times starting at zero')
        if positions and np.max(np.abs(positions[-1][-1]-q[0]))>.002:
            raise ValueError('Motion segments have discontinuous joint positions')
        begin=1 if times else 0
        times.append(t[begin:]+offset);positions.append(q[begin:]);offset+=t[-1]
    return np.concatenate(times),np.vstack(positions)
