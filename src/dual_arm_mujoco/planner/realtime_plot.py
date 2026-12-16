#!/usr/bin/env python3
"""Live Qt signal monitor reading committed C++ CSV rows while physics is running."""
import argparse
import json
from pathlib import Path
import time
import signal
import numpy as np


def live_columns():
    names=['time_s','wall_time_s']
    for side in ('left','right'):
        for j in range(1,7):
            names += [f'{side}_j{j}_{field}' for field in
                      ('q_ref_rad','q_rad','dq_rad_s','tau_pd_Nm','tau_ff_Nm','tau_cmd_Nm',
                       'dq_ref_rad_s','smc_s_rad_s','smc_tau_equivalent_Nm','smc_tau_linear_Nm',
                       'smc_tau_switch_Nm','smc_tau_requested_Nm')]
        names += [f'aux_{side}_spindle_joint_{field}' for field in ('reference','position','actuator_force')]
        names += [f'aux_bolt_{side}_{i}_depth_position' for i in range(1,4)]
        names += [side+'_gripper_ctrl_0_255']
    return names+['controller_smc_enabled','smc_phi_rad_s']


class CsvTail:
    """Never parse a partial row, replay old rows, or wait for recording.json."""
    def __init__(self,path):
        self.path=Path(path);self.stream=None;self.pending=b'';self.indices=None
        self.names=live_columns();self.rows=0;self.phase='Waiting for simulator'

    def poll(self):
        if self.stream is None:
            if not self.path.exists():return np.empty((0,len(self.names)))
            self.stream=self.path.open('rb')
        if self.path.stat().st_size<self.stream.tell():
            raise RuntimeError('Live CSV was truncated; start a new recording directory')
        self.pending+=self.stream.read(8*1024*1024)
        lines=self.pending.split(b'\n');self.pending=lines.pop()
        rows=[]
        for line in lines:
            if not line:continue
            fields=line.decode('utf8').rstrip('\r').split(',')
            if self.indices is None:
                numeric_names=[n for n in fields if n!='phase']
                optional=lambda n: 'smc_' in n or n.endswith('dq_ref_rad_s')
                self.indices=[numeric_names.index(n) if n in numeric_names else (-1 if optional(n) else numeric_names.index(n)) for n in self.names]
                self.numeric_count=len(numeric_names)
                continue
            if len(fields)!=self.numeric_count+1:
                raise ValueError('Unexpected live CSV row width')
            self.phase=fields[2]
            values=np.fromstring(','.join(fields[:2]+fields[3:]),sep=',')
            if len(values)!=self.numeric_count or not np.isfinite(values).all():
                raise ValueError('Invalid live CSV values')
            rows.append(np.array([values[i] if i>=0 else np.nan for i in self.indices]))
        self.rows+=len(rows)
        return np.asarray(rows).reshape(-1,len(self.names))

    def close(self):
        if self.stream:self.stream.close()


class SampleBuffer:
    def __init__(self,columns,capacity=450000):
        self.columns=columns;self.capacity=capacity
        self.data=np.empty((capacity,len(columns)));self.count=0;self.cursor=0

    def append(self,rows):
        rows=rows[-self.capacity:];n=len(rows)
        if not n:return
        first=min(n,self.capacity-self.cursor)
        self.data[self.cursor:self.cursor+first]=rows[:first]
        if first<n:self.data[:n-first]=rows[first:]
        self.cursor=(self.cursor+n)%self.capacity;self.count=min(self.capacity,self.count+n)

    def view(self,seconds):
        if self.count<self.capacity:a=self.data[:self.count]
        elif self.cursor:a=np.concatenate((self.data[self.cursor:],self.data[:self.cursor]))
        else:a=self.data
        if len(a) and seconds:
            a=a[np.searchsorted(a[:,0],a[-1,0]-seconds):]
        return a


def create_monitor(directory,refresh_ms=100):
    import pyqtgraph as pg
    from pyqtgraph.Qt import QtCore,QtWidgets
    pg.setConfigOptions(antialias=False,background='white',foreground='#222222')

    class Monitor(QtWidgets.QMainWindow):
        def __init__(self):
            super().__init__();self.directory=Path(directory);self.directory.mkdir(parents=True,exist_ok=True)
            self.tail=CsvTail(self.directory/'control_signals.csv');self.buffer=SampleBuffer(self.tail.names)
            self.index={n:i for i,n in enumerate(self.tail.names)}
            self.frames=0;self.live_frames=0;self.last_health=0.;self.last_snapshot=0.;self.last_drawn=-1
            self.setWindowTitle('ROS 2 — LIVE control signals | 500 Hz recording / 10 Hz display')
            self.setStyleSheet('QWidget { background: white; color: #222222; } QTabBar::tab:selected { background: #e5efff; }')
            root=QtWidgets.QWidget();layout=QtWidgets.QVBoxLayout(root);self.setCentralWidget(root)
            self.status=QtWidgets.QLabel('LIVE — waiting for the first physics sample');layout.addWidget(self.status)
            controls=QtWidgets.QHBoxLayout()
            controls.addWidget(QtWidgets.QLabel('Time window:'))
            self.window=QtWidgets.QComboBox();self.window.addItems(['30 seconds','60 seconds','Full run (up to 15 min)'])
            self.window.setCurrentIndex(2);controls.addWidget(self.window)
            self.legend=QtWidgets.QLabel('Setpoint: blue dashed | Actual: red')
            controls.addWidget(self.legend)
            controls.addStretch();layout.addLayout(controls)
            self.tabs=QtWidgets.QTabWidget();layout.addWidget(self.tabs);self.groups=[]
            colors={'q_ref_rad':'#1565c0','q_rad':'#d32f2f','dq_rad_s':'#d32f2f',
                    'dq_ref_rad_s':'#1565c0','smc_s_rad_s':'#d32f2f',
                    'tau_pd_Nm':'#757575','tau_ff_Nm':'#2e7d32','tau_cmd_Nm':'#d32f2f'}
            for title,fields,unit in [('Joint positions',('q_ref_rad','q_rad'),'rad'),
                                      ('Joint velocities',('dq_ref_rad_s','dq_rad_s'),'rad/s'),
                                      ('Joint torques',('tau_pd_Nm','tau_ff_Nm','tau_cmd_Nm'),'Nm')]:
                grid=pg.GraphicsLayoutWidget();group=[]
                for c,side in enumerate(('left','right')):
                    for j in range(1,7):
                        plot=grid.addPlot(row=j-1,col=c,title=f'{side} J{j}')
                        plot.setLabel('left',unit);plot.showGrid(x=True,y=True,alpha=.15)
                        plot.setClipToView(True);plot.setDownsampling(auto=True,mode='peak')
                        plot.setLimits(minYRange=.1 if title=='Joint positions' else .05 if title=='Joint velocities' else 1.)
                        if j==6:plot.setLabel('bottom','Simulation time',units='s')
                        curves=[]
                        for f in fields:
                            style=QtCore.Qt.DashLine if f in ('q_ref_rad','dq_ref_rad_s') else QtCore.Qt.SolidLine
                            curves.append((plot.plot(pen=pg.mkPen(colors[f],width=1.5,style=style)),f'{side}_j{j}_{f}',1.))
                        group.append((plot,curves))
                self.tabs.addTab(grid,title);self.groups.append(group)
            grid=pg.GraphicsLayoutWidget();group=[]
            for c,side in enumerate(('left','right')):
                specs=[('Spindle turns',[(f'aux_{side}_spindle_joint_reference','#1565c0',1/(2*np.pi)),
                                        (f'aux_{side}_spindle_joint_position','#d32f2f',1/(2*np.pi))]),
                       ('Spindle torque [Nm]',[(f'aux_{side}_spindle_joint_actuator_force','#d32f2f',1.)]),
                       ('Insertion depth [mm]',[(f'aux_bolt_{side}_{i}_depth_position',color,1000.)
                                                for i,color in enumerate(('#d32f2f','#d32f2f','#d32f2f'),1)]),
                       ('Gripper command [0..255]',[(side+'_gripper_ctrl_0_255','#1565c0',1.)])]
                for row,(title,signals) in enumerate(specs):
                    plot=grid.addPlot(row=row,col=c,title=side+' — '+title)
                    plot.showGrid(x=True,y=True,alpha=.15);plot.setClipToView(True);plot.setDownsampling(auto=True,mode='peak')
                    plot.setLabel('bottom','Simulation time',units='s')
                    if row==2:plot.addLine(y=20,pen=pg.mkPen('#1565c0',style=QtCore.Qt.DashLine))
                    curves=[]
                    for i,(key,color,scale) in enumerate(signals):
                        style=QtCore.Qt.DashLine if key.endswith('reference') else (
                            (QtCore.Qt.SolidLine,QtCore.Qt.DashLine,QtCore.Qt.DotLine)[i] if row==2 else QtCore.Qt.SolidLine)
                        curves.append((plot.plot(pen=pg.mkPen(color,width=1.5,style=style)),key,scale))
                    group.append((plot,curves))
            self.tabs.addTab(grid,'Spindles / depth / grippers');self.groups.append(group)
            grid=pg.GraphicsLayoutWidget();group=[]
            for c,side in enumerate(('left','right')):
                for j in range(1,7):
                    plot=grid.addPlot(row=j-1,col=c,title=f'{side} J{j} — sliding surface')
                    plot.setLabel('left','s [rad/s]');plot.showGrid(x=True,y=True,alpha=.15)
                    plot.setClipToView(True);plot.setDownsampling(auto=True,mode='peak');plot.setLimits(minYRange=.08)
                    plot.addLine(y=0,pen=pg.mkPen('#1565c0',style=QtCore.Qt.DashLine))
                    group.append((plot,[(plot.plot(pen=pg.mkPen('#d32f2f',width=1.5)),f'{side}_j{j}_smc_s_rad_s',1.)]))
            self.tabs.addTab(grid,'SMC sliding surfaces');self.groups.append(group)
            self.tabs.currentChanged.connect(lambda _:self.draw())
            self.window.currentIndexChanged.connect(lambda _:self.draw())
            screen=QtWidgets.QApplication.primaryScreen().availableGeometry()
            self.resize(screen.width()//2-20,min(1000,screen.height()-60))
            self.move(screen.x()+screen.width()//2,screen.y()+20)
            self.timer=QtCore.QTimer(self);self.timer.timeout.connect(self.tick);self.timer.start(refresh_ms)

        def draw(self):
            seconds=(30,60,None)[self.window.currentIndex()];a=self.buffer.view(seconds)
            if not len(a):return
            x=a[:,0];end=float(x[-1]);start=float(x[0])
            smc=bool(a[-1,self.index['controller_smc_enabled']]==1)
            self.legend.setText('Setpoint: blue dashed | Actual: red | '+('SMC: model grey, linear+switch green, total red' if smc else 'PD grey, bias FF green, total red'))
            for plot,curves in self.groups[self.tabs.currentIndex()]:
                for curve,key,scale in curves:
                    if smc and key.endswith('tau_pd_Nm'):
                        values=a[:,self.index[key.replace('tau_pd_Nm','smc_tau_equivalent_Nm')]]
                    elif smc and key.endswith('tau_ff_Nm'):
                        values=a[:,self.index[key.replace('tau_ff_Nm','smc_tau_linear_Nm')]]+a[:,self.index[key.replace('tau_ff_Nm','smc_tau_switch_Nm')]]
                    else:values=a[:,self.index[key]]
                    curve.setData(x,values*scale)
                plot.setXRange(start,max(start+1.,end),padding=0)
            self.last_drawn=self.tail.rows

        def tick(self):
            try:
                block=self.tail.poll();self.buffer.append(block)
                closed=(self.directory/'recording.json').exists()
                if len(block):
                    self.draw();self.frames+=1;self.live_frames+=int(not closed)
                now=time.monotonic()
                if not len(self.buffer.view(1)):return
                last=self.buffer.view(1)[-1]
                self.status.setText(f'{"COMPLETE" if closed else "LIVE"} | t = {last[0]:.3f} s | '
                    f'{self.tail.phase} | {self.tail.rows:,} physics samples | {self.frames} live refreshes')
                if now-self.last_health>=1:
                    health={'recording_closed':closed,'sim_time_s':float(last[0]),'phase':self.tail.phase,
                            'source_samples_received':self.tail.rows,'display_updates':self.frames,
                            'updates_before_recording_closed':self.live_frames,'refresh_target_hz':1000/refresh_ms,
                            'recording_rate_hz':500,'display_source':'growing C++ control_signals.csv; no interpolation',
                            'tab':self.tabs.tabText(self.tabs.currentIndex())}
                    health.update(background='white',setpoint_color='blue',actual_color='red')
                    health['controller']='smc' if last[self.index['controller_smc_enabled']]==1 else 'pd'
                    temp=self.directory/'realtime_status.json.tmp';temp.write_text(json.dumps(health,indent=2)+'\n')
                    temp.replace(self.directory/'realtime_status.json');self.last_health=now
                if (not closed and now-self.last_snapshot>=10) or (closed and not getattr(self,'final_snapshot',False)):
                    self.grab().save(str(self.directory/'realtime_plot.png'));self.last_snapshot=now
                    if closed:self.final_snapshot=True
            except Exception as exc:
                (self.directory/'realtime_error.txt').write_text(str(exc))
                self.timer.stop();raise

        def closeEvent(self,event):
            self.timer.stop();self.tail.close();super().closeEvent(event)

    return Monitor()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--directory',required=True,type=Path)
    parser.add_argument('--refresh-ms',type=int,default=100)
    args=parser.parse_args()
    if args.refresh_ms<50:parser.error('refresh-ms must be at least 50')
    from pyqtgraph.Qt import QtWidgets
    app=QtWidgets.QApplication([]);window=create_monitor(args.directory,args.refresh_ms)
    signal.signal(signal.SIGINT,lambda *_:app.quit())
    signal.signal(signal.SIGTERM,lambda *_:app.quit())
    window.show();code=app.exec_();window.close();return code

if __name__=='__main__':raise SystemExit(main())
