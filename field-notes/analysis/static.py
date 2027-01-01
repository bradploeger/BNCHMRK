import math
import numpy as np
def ec(la,lo,h):
    a=6378137;e2=.00669438002290;la,lo=map(math.radians,(la,lo));n=a/math.sqrt(1-e2*math.sin(la)**2);return np.array([(n+h)*math.cos(la)*math.cos(lo),(n+h)*math.cos(la)*math.sin(lo),(n*(1-e2)+h)*math.sin(la)])
