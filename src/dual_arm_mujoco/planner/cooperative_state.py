"""One-slot physical handoff transaction, independent of motion timing."""
class HandoffBuffer:
    def __init__(self):self.object=None;self.owner=None
    def acquire(self,side):
        if side not in ('left','right'):raise ValueError('Unknown handoff arm')
        if self.owner is not None:raise RuntimeError('Handoff zone is occupied')
        if side=='left' and self.object is not None:raise RuntimeError('Handoff slot is full')
        if side=='right' and self.object is None:raise RuntimeError('No handed-off fastener available')
        self.owner=side
    def placed(self,name):
        if self.owner!='left' or self.object is not None:raise RuntimeError('Invalid feeder placement')
        self.object=name
    def picked(self,name):
        if self.owner!='right' or self.object!=name:raise RuntimeError('Installer may only pick the delivered fastener')
        self.object=None
    def release(self,side):
        if self.owner!=side:raise RuntimeError('Wrong handoff zone owner')
        self.owner=None
