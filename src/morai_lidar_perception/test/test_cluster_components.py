import numpy as np
from morai_lidar_perception.detection_core import _component_groups


def reference_groups(adjacency,low):
    visited=np.zeros(len(low),bool);groups=[]
    for seed in np.argsort(low,kind='stable'):
        if visited[seed]:continue
        visited[seed]=True;queue=[seed];indices=[]
        while queue:
            current=queue.pop();indices.append(current)
            for index in adjacency[current]:
                if visited[index] or low[index]!=low[current]:continue
                visited[index]=True;queue.append(index)
        if not low[seed]:
            attached={j for i in indices for j in adjacency[i] if low[j] and not visited[j]}
            for j in attached:visited[j]=True
            indices.extend(attached)
        groups.append(tuple(sorted(indices)))
    return groups


def test_compiled_graph_preserves_tall_first_attachment_and_low_bridge_rules():
    rng=np.random.default_rng(52)
    for _ in range(60):
        n=45;a=rng.random((n,n))<.035;a=a|a.T|np.eye(n,dtype=bool)
        low=rng.random(n)<.4;rows,cols=np.nonzero(a)
        actual=[tuple(sorted(g)) for g in _component_groups(n,rows,cols,low)]
        assert actual==reference_groups([np.flatnonzero(row) for row in a],low)
