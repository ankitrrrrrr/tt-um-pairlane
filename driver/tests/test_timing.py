import pytest
from pairlane.timing import budget
from pairlane.pulse_reply import program

def test_pulse_intervals():
    w=program()
    assert len(w)==36
    assert budget(w,[2],0)==(6,100)
    assert budget(w,[33],3)==(6,100)
    assert budget(w,[7,*range(8,32)],1)[0]==25
    assert budget(w,[2,2],5,50_000_000)==(60,1200)

def test_out_of_range():
    for pc,div,hz in [(-1,1,1),(36,1,1),(0,-1,1),(0,65536,1),(0,1,0)]:
        with pytest.raises(ValueError):
            budget(program(),[pc],div,hz)
