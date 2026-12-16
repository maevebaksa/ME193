"""Native ME193 Qt application, styled with the ME134 native app's components."""
from __future__ import annotations
import json
import math
import os
from pathlib import Path
import time
from PySide6.QtCore import Qt, QTimer, QPointF, QRectF, QEvent
from PySide6.QtGui import QColor, QPainter, QPen
from PySide6.QtWidgets import (QApplication, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout, QStackedWidget,
    QLineEdit, QCheckBox, QProgressBar, QFrame, QScrollArea, QFileDialog, QListWidget,
    QPlainTextEdit, QPushButton)
from .wifi import DIRECT_IP, WifiMonitor
from me193.robot.hardware import ARM_DEFAULTS
from .audio_notices import AudioNotices, Mixer
from .theme import STYLE, label, button, row, card, number, InlinePanel, InlineChoice, Pad, MaterialSlider, TouchButton
from me193.foot_diagnostics import LEGS, MODEL_ID
from me193.gait_catalog import INVERTED_IDS, can_pair, compatible, fingerprint, fixed_foot_catalog
from me193.shared import validate_gait, LOGICAL_SERVO_IDS, LEG_JOINTS
from .pairing import save_pairing, forget_pairing, load_ssh_credentials, save_ssh_credentials, forget_ssh_credentials


CALIBRATION_MESSAGES = {
    'servo_calibration_release': 'Release sent. Check all ten joints move freely.',
    'servo_calibration_capture_all': 'All 10 straight positions saved. Robot disarmed.',
    'servo_calibration_reset_legs': 'All 8 leg offsets reset to 0°. Arm offsets and foot trims preserved.',
    'servo_calibration_move': '120° move sent. Offsets unchanged. Use Stand before walking.',
}


def clear_layout(layout):
    while layout.count():
        item=layout.takeAt(0)
        if item.widget(): item.widget().deleteLater()
        elif item.layout(): clear_layout(item.layout())


def joint_title(name):
    names={'fl':'FL','fr':'FR','rl':'BL','rr':'BR','arm_l':'Arm motor 1','arm_r':'Arm motor 2'}
    if name in names:return names[name]
    part,_,joint=name.partition('_')
    return names.get(part,part)+' · '+joint


class SpeedCap(InlineChoice):
    def showPopup(self):
        title = 'Walk' if self is self.owner.speed_choice else 'Turn'
        panel,box = self.owner.dialog(title+' speed cap')
        value = label('', 'heading')
        value.setAlignment(Qt.AlignCenter)
        slider = MaterialSlider(Qt.Horizontal)
        slider.setRange(5,100)
        slider.setSingleStep(1)
        slider.setPageStep(5)
        slider.setMinimumHeight(56)
        slider.valueChanged.connect(lambda n:value.setText(f'{n}%'))
        slider.setValue(round(100*self.currentData()))
        value.setText(f'{slider.value()}%')
        box.addLayout(row(button('−1%',lambda:slider.setValue(slider.value()-1)),value,
                          button('+1%',lambda:slider.setValue(slider.value()+1))))
        box.addWidget(slider)
        presets=QHBoxLayout()
        for n in (25,50,75,100):
            presets.addWidget(button(f'{n}%',lambda checked=False,n=n:slider.setValue(n)))
        box.addLayout(presets)
        def select():
            cap=slider.value()/100
            if self.findData(cap)<0:
                self.addItem(f'{slider.value()}%',cap)
            self.setCurrentIndex(self.findData(cap))
            panel.accept()
        panel.actions.addWidget(button('Use cap',select,'primary'))
        panel.open()


class Gamepad:
    """SDL's mapped controller supports Steam Input and four stick axes."""
    def __init__(self):
        os.environ.setdefault('PYGAME_HIDE_SUPPORT_PROMPT','1')
        import pygame
        from pygame._sdl2 import controller
        self.pg,self.api=pygame,controller
        pygame.init();pygame.joystick.init();controller.init();self.device=None

    def poll(self):
        pg=self.pg;pg.event.pump()
        if self.device is not None and not self.device.attached():self.device=None
        if self.device is None:
            for i in range(self.api.get_count()):
                if self.api.is_controller(i):self.device=self.api.Controller(i);break
        if self.device is None:return (0.,0.,0.,0.),set(),False
        names={'a':pg.CONTROLLER_BUTTON_A,'b':pg.CONTROLLER_BUTTON_B,'x':pg.CONTROLLER_BUTTON_X,
               'y':pg.CONTROLLER_BUTTON_Y,'lb':pg.CONTROLLER_BUTTON_LEFTSHOULDER,
               'rb':pg.CONTROLLER_BUTTON_RIGHTSHOULDER,
               'left':pg.CONTROLLER_BUTTON_DPAD_LEFT,'right':pg.CONTROLLER_BUTTON_DPAD_RIGHT,
               'up':pg.CONTROLLER_BUTTON_DPAD_UP,'down':pg.CONTROLLER_BUTTON_DPAD_DOWN}
        axes=tuple(max(-1,min(1,self.device.get_axis(a)/32767)) for a in
            (pg.CONTROLLER_AXIS_LEFTX,pg.CONTROLLER_AXIS_LEFTY,pg.CONTROLLER_AXIS_RIGHTX,pg.CONTROLLER_AXIS_RIGHTY))
        return axes,{name for name,key in names.items() if self.device.get_button(key)},True


class BeaconMap(QWidget):
    def __init__(self,owner):
        super().__init__();self.owner=owner;self.setMinimumSize(260,200)
    def paintEvent(self,event):
        p=QPainter(self);p.setRenderHint(QPainter.Antialiasing);p.fillRect(self.rect(),QColor('#192127'))
        anchors=self.owner.anchors;width=max([2.,*[a['x'] for a in anchors.values()]]);height=max([2.,*[a['y'] for a in anchors.values()]])
        scale=min((self.width()-60)/width,(self.height()-60)/height);ox=(self.width()-width*scale)/2;oy=(self.height()-height*scale)/2
        p.setPen(QPen(QColor('#3f6374'),2));p.setBrush(QColor('#102b3e'));p.drawRoundedRect(QRectF(ox,oy,width*scale,height*scale),16,16)
        live={str(d.get('id')) for d in self.owner.beacons}
        for identity,a in anchors.items():
            x,y=ox+a['x']*scale,oy+a['y']*scale;p.setPen(Qt.NoPen);p.setBrush(QColor('#98cbff' if identity in live else '#52616d'));p.drawEllipse(QPointF(x,y),15,15)
            p.setPen(QColor('#001d32' if identity in live else '#ffffff'));p.drawText(QRectF(x-15,y-15,30,30),Qt.AlignCenter,identity)


class MissionControl(QWidget):
    WIFI_ATTEMPTS = 10

    def __init__(self,backend,config,gait_dir,config_dir=None,preview=False):
        super().__init__();self.backend=backend;self.config=config;self.gait_dir=Path(gait_dir);self.preview=preview;self.updating=False
        self.config_dir=Path(config_dir or Path.home()/'.config/me193');self.connected=False;self.active=True;self.page=0;self.overlays=[]
        self.held=False;self.touch_move=(0.,0.);self.touch_arm=(0.,0.);self.previous=set();self.inhibit=True;self.was_driving=False;self.last_drive=0.;self.beacons=[];self.beacon_page=0;self.gaits=[];self.pending_gait=None;self.pending_speed=None;self.gait_switch_stage=None;self.gait_switch_deadline=0.
        self.paths=self.load('paths.json',{});self.anchors=self.load('anchors.json',{});self.prefs=self.load('native.json',{})
        self.pump_source=None
        self.next_pump_refresh=0.
        self.release_until=0.
        self.steps=[{'command':'forward','cycles':10},{'command':'left','cycles':10},{'command':'forward','cycles':10},{'command':'grab','cycles':1}]
        self.setWindowTitle('ME193');self.resize(1280,800);self.setMinimumSize(1000,680);self.setStyleSheet(STYLE)
        self.build();self.backend.telemetry.connect(self.on_telemetry);self.backend.completed.connect(self.on_completed);self.backend.failed.connect(self.on_failed);self.backend.connected_changed.connect(self.on_connected)
        if hasattr(self.backend,'update_progress'):self.backend.update_progress.connect(self.update_message)
        self.normal_endpoint = None
        self.direct_ssid = ''
        self.wifi_retries = 0
        if not preview and not config.get('_demo'):
            self.wifi_monitor = WifiMonitor(self)
        self.gamepad=None
        if not preview:
            try:self.gamepad=Gamepad()
            except Exception as exc:self.message('Gamepad unavailable · '+str(exc))
        self.audio=AudioNotices(self.load('audio.json',{}),None)
        self.b_since=None
        self.b_fired=False
        self.audio_error=''
        if not preview:
            self.start_audio()
        self.refresh_audio_button()
        self.timer=QTimer(self);self.timer.timeout.connect(self.tick);self.timer.start(33)
        self.heartbeat=QTimer(self);self.heartbeat.timeout.connect(self.send_heartbeat);self.heartbeat.start(200)
        self.update_timer=QTimer(self);self.update_timer.timeout.connect(self.auto_update);self.update_timer.start(600000)
        QApplication.instance().applicationStateChanged.connect(self.app_state)
        self.reload_gaits();self.render_steps();self.render_saved();self.set_page(0,initial=True)

    def load(self,name,fallback):
        try:return json.loads((self.config_dir/name).read_text(encoding='utf-8'))
        except (ValueError,OSError):return fallback
    def save(self,name,value):
        self.config_dir.mkdir(parents=True,exist_ok=True);path=self.config_dir/name;temp=path.with_suffix('.tmp');temp.write_text(json.dumps(value,indent=2),encoding='utf-8');temp.replace(path)
    def update_message(self,text):
        self.message(text)
        if getattr(self,'ssh_panel',None) and getattr(self,'ssh_is_imu',False):
            self.ssh_status.setText(text)
    def message(self,text):self.notice.setText(str(text)[:400]);self.notice.setToolTip(str(text))
    def motion_change_pending(self):return self.pending_gait is not None or self.pending_speed is not None
    def send(self,kind,payload=None):
        if kind in ('estop','disarm','servo_calibration_release','pump','valve'):
            self.pump_source=None
            self.release_until=0.
        if self.motion_change_pending() and kind in ('estop','disarm','servo_calibration_release'):self.finish_gait_switch()
        if self.motion_change_pending() and kind=='manual' and any((payload or {}).get(axis,0) for axis in ('forward','turn','arm_x','arm_y')):return False
        if self.updating and kind not in ('estop','disarm'):return
        if not self.connected and kind!='estop':self.message('Connect to the robot in System first.');return
        if kind=='manual' and payload:
            gait=next((g for g in self.gaits if g['id']==getattr(self,'telemetry',{}).get('gait')),None)
            if gait and not self.telemetry.get('pivot_id') and gait.get('metadata',{}).get('allow_turning') is False:
                payload=dict(payload,turn=0.)
        return self.backend.command(kind,payload or {})
    def dialog(self,title):
        panel=InlinePanel(self,title);return panel,panel.content
    def reset_input(self):
        self.held=False;self.inhibit=True;self.was_driving=False;self.touch_move=self.touch_arm=(0.,0.)
        if hasattr(self,'move_pad'):
            pad=self.move_pad
            pad.touch_id=None;pad.held=False;pad.x=pad.y=0
            self.show_drive((0.,0.,0.,0.))
            self.preview_turn=False
    def stop_motion(self):
        if self.motion_change_pending():self.finish_gait_switch()
        self.reset_input()
        if self.connected and getattr(self,'telemetry',{}).get('armed') is not False:self.send('manual',dict(forward=0,turn=0,arm_x=0,arm_y=0))
    def stop(self):self.reset_input();self.send('estop');self.message('Emergency stop requested · waiting for robot acknowledgement')
    def set_page(self,page,initial=False):
        if not initial:
            for panel in list(reversed(self.overlays)):panel.reject()
            self.stop_motion()
        self.page=page;self.pages.setCurrentIndex(page)
        for i,b in enumerate(self.nav):b.setChecked(i==page)
        if hasattr(self,'input_hint'):self.input_hint.setVisible(page!=0)
        if hasattr(self,'title_label'):self.title_label.setVisible(page!=0)
    def build(self):
        root=QVBoxLayout(self);root.setContentsMargins(28,20,28,18);root.setSpacing(16)
        self.connection=label('Offline','muted');self.stop_button=button('E-stop | B 1s',self.stop,'stop');self.stop_button.setMinimumWidth(150)
        self.title_label=label('ME193','title');header=row(self.title_label);header.addStretch()
        self.tracking_warning=label('','muted');self.tracking_warning.setStyleSheet('color:#ffb4ab')
        header.addWidget(self.tracking_warning);header.addWidget(self.connection);header.addSpacing(20);header.addWidget(self.stop_button);root.addLayout(header)
        self.nav=[];navigation=QHBoxLayout();navigation.setSpacing(12)
        for i,text in enumerate(['Drive','Paths','Beacons','System']):
            b=button(text,lambda i=i:self.set_page(i));b.setCheckable(True);navigation.addWidget(b);self.nav.append(b)
        root.addLayout(navigation);self.pages=QStackedWidget();root.addWidget(self.pages,1)
        self.build_drive();self.build_paths();self.build_beacons();self.build_system()
        self.notice=label('','notice');self.notice.setMinimumHeight(24);self.notice.setWordWrap(True)
        self.input_hint=label('L1 Hold to move    X Pump    Y Release    B 1s E-stop','muted');footer=row(self.notice);footer.addStretch();footer.addWidget(self.input_hint);root.addLayout(footer)
    def build_drive(self):
        page=QWidget();layout=QVBoxLayout(page);layout.setContentsMargins(0,0,0,0);layout.setSpacing(16)
        layout.addLayout(row(button('Arm',lambda:self.send('arm'),'primary'),button('Trot Stand',lambda:self.send('trot_stand')),button('Basic Stand',lambda:self.send('startup')),button('Shutdown',lambda:self.send('shutdown')),button('Disarm',lambda:self.send('disarm'))))
        content=QHBoxLayout();content.setSpacing(16);controls,box=card();controls.setMaximumWidth(390);box.setSpacing(8)
        self.available_gaits=None
        self.gait_choice=InlineChoice(self)
        self.pause_cycle=button('Pause',self.stop_motion)
        self.pause_cycle.hide()
        self.gait_choice.currentIndexChanged.connect(lambda _:self.select_gait())
        self.pivot_choice=InlineChoice(self)
        self.right_pivot_choice=InlineChoice(self)
        self.right_pivot_choice.currentIndexChanged.connect(lambda _:self.select_gait(pivot_edit=True))
        self.pending_pivot=None
        self.pending_right_pivot=None
        self.pivot_choice.currentIndexChanged.connect(lambda _:self.select_gait(pivot_edit=True))
        box.addWidget(self.pause_cycle)
        self.speed_label=label('Speed','muted');box.addWidget(self.speed_label)
        self.speed_choice=SpeedCap(self)
        self.turn_speed_choice=SpeedCap(self)
        self.speed_dirty=False
        self.pending_turn_speed=None
        speeds=QGridLayout()
        for i,(title,choice) in enumerate((('Walk cap',self.speed_choice),('Turn cap',self.turn_speed_choice))):
            for percent in (25,50,75,100):
                choice.addItem(str(percent)+'%',percent/100)
            choice.currentIndexChanged.connect(self.speed_edited)
            speeds.addWidget(label(title,'muted'),i,0)
            speeds.addWidget(choice,i,1)
        self.turn_speed_choice.setEnabled(False)
        self.turn_speed_choice.setText('Linked')
        self.speed_label.setVisible(self.config.get('model_id')!=MODEL_ID)
        self.apply_speed_button=button('Apply',self.apply_speed)
        speeds.addWidget(self.apply_speed_button,0,2,2,1)
        speeds.setColumnStretch(1,1)
        box.addLayout(speeds)
        self.audio_button=button('Audio notices',self.audio_dialog)
        box.addWidget(self.audio_button)
        box.addStretch();self.hold_button=button('L1  Hold to move',role='primary');self.hold_button.setMinimumHeight(60);self.hold_button.pressed.connect(lambda:self.set_hold(True));self.hold_button.released.connect(lambda:self.set_hold(False));box.addWidget(self.hold_button)
        pump_button=button('X  Hold to pump')
        pump_button.pressed.connect(lambda:self.start_pump('touch'))
        pump_button.released.connect(lambda:self.pause_pump('touch'))
        box.addLayout(row(pump_button,button('Y  Release',self.release_grip)))
        self.imu_button=button('IMU',self.imu_dialog)
        box.addLayout(row(button('Pneumatics',self.pneumatics_dialog),self.imu_button))
        self.output_label=label('Pump off · Valve off','muted');box.addWidget(self.output_label);content.addWidget(controls,2)
        visual,box=card();pads=QHBoxLayout();pads.setSpacing(12)
        selectors=QHBoxLayout()
        for title,choice in [('Walk',self.gait_choice),('Left turn',self.pivot_choice),('Right turn',self.right_pivot_choice)]:
            column=QVBoxLayout()
            caption=label(title,'muted')
            if choice is self.pivot_choice:
                self.pivot_caption=caption
            elif choice is self.right_pivot_choice:
                self.right_pivot_caption=caption
            column.addWidget(caption)
            column.addWidget(choice)
            selectors.addLayout(column,1)
        box.addLayout(selectors)
        self.move_pad=Pad()
        self.preview_turn=False
        self.touch_mode=button('Touch: Drive',self.switch_touch_mode)
        self.touch_mode.setCheckable(True)
        self.move_pad.changed.connect(lambda x,y,h:self.pad_changed('arm' if self.touch_mode.isChecked() else 'move',x,y,h))
        pads.addWidget(self.move_pad,1)
        readout=QVBoxLayout()
        readout.addStretch()
        self.stick_value=label('0%','heading')
        self.requested_value=label('0%','heading')
        self.rate_value=label('—','heading')
        self.direction_label=label('Stick','muted')
        for caption,field in ((self.direction_label,self.stick_value),(label('After cap','muted'),self.requested_value),
                              (label('Pi gait rate','muted'),self.rate_value)):
            readout.addWidget(caption)
            readout.addWidget(field)
            readout.addSpacing(6)
        readout.addWidget(self.touch_mode)
        readout.addStretch()
        pads.addLayout(readout)
        box.addLayout(pads,1)
        self.gamepad_label=label('Shoulder   Left (−)   Right (+)       |       Elbow   Up (+)   Down (−)')
        self.gamepad_label.setAlignment(Qt.AlignCenter)
        box.addWidget(self.gamepad_label)
        self.drive_status=label('Select a gait, arm, then hold L1 to move.','muted');self.drive_status.setWordWrap(True);self.drive_status.hide();content.addWidget(visual,3);layout.addLayout(content,1);self.pages.addWidget(page)
    def imu_dialog(self):
        panel,box=self.dialog('IMU correction')
        status=label('')
        status.setWordWrap(True)
        box.addWidget(status)
        box.addWidget(label('Inverted driving only. Off keeps sensor readings available.','muted'))
        def setup():
            panel.accept()
            self.ssh_pair_dialog(imu=True)
        panel.actions.addWidget(button('Set up inverted IMU on Pi',setup,'primary'))
        def recalibrate():
            if self.send('imu_recalibrate'):
                status.setText('Recalibrating. Keep the robot still.')
        reset=button('Recalibrate',recalibrate)
        panel.actions.addWidget(reset)
        options={}
        def refresh(telemetry):
            imu=telemetry.get('imu',{})
            state=imu.get('state','unavailable')
            reset.setEnabled(state not in ('not configured','unavailable') and not state.startswith('IMU offline'))
            ready=state=='ready'
            if ready:
                state+=f"   Roll {imu['roll_deg']:+.1f}°   Pitch {imu['pitch_deg']:+.1f}°"
            elif state=='not configured':
                state+='   Choose Set up inverted IMU on Pi below.'
            status.setText(f"Sensor {state}   |   Correction {imu.get('strength','unknown')}")
            for value,option in options.items():
                option.setEnabled(value=='off' or ready)
        def choose(value):
            self.send('imu_correction',{'strength':value})
            panel.reject()
        for value,title in [('off','Off'),('low','Low   1 mm'),('normal','Normal   2 mm'),('strong','Strong   3 mm')]:
            option=button(title,lambda checked=False,v=value:choose(v))
            options[value]=option
            box.addWidget(option)
        refresh(getattr(self,'telemetry',{}))
        self.backend.telemetry.connect(refresh)
        panel.finished.connect(lambda _:self.backend.telemetry.disconnect(refresh))
        panel.open()

    def start_audio(self):
        try:
            self.audio.mixer=Mixer()
            self.audio_error=''
        except Exception as exc:
            self.audio_error=str(exc)
            self.audio.mixer=None

    def refresh_audio_button(self):
        status='On' if self.audio.settings['enabled'] else 'Off'
        if self.audio_error:status='Unavailable'
        self.audio_button.setText('Audio notices   '+status)

    def audio_dialog(self):
        panel,box=self.dialog('Audio notices')
        cfg=self.audio.settings
        if not self.audio.mixer and not self.preview:self.start_audio()
        fields={}
        def check(key,title):
            item=QCheckBox(title)
            item.setChecked(cfg[key])
            fields[key]=item
            return item
        voice=button('Test voice',lambda:preview('hold'))
        voice.setEnabled(self.audio.mixer is not None)
        box.addLayout(row(check('enabled','Enable audio'),check('speech','Speech'),voice))
        def preview(key):
            if self.audio.mixer:
                self.audio.mixer.preview(key)
        for key,title in [('bmw','BMW walk / reverse'),('bmw_turn','BMW left / right'),('daf','DAF tilt loop'),('stall','DAF red on lag / stall'),('fall','SpongeBob fail')]:
            line=row(check(key,title))
            line.addStretch()
            if key in ('daf','bmw','bmw_turn'):
                name='daf_deg' if key=='daf' else key+'_pct'
                field=number(cfg[name],5,55) if key=='daf' else number(cfg[name],0,100)
                field.setSuffix('°' if key=='daf' else '%')
                field.setButtonSymbols(field.ButtonSymbols.NoButtons)
                field.setFixedWidth(84)
                fields[name]=field
                line.addWidget(label('above' if key=='daf' else 'at','muted'))
                line.addWidget(button('−',field.stepDown))
                line.addWidget(field)
                line.addWidget(button('+',field.stepUp))
            test=button('Test',lambda k=key:preview('bmw' if k=='bmw_turn' else k))
            test.setEnabled(self.audio.mixer is not None)
            line.addWidget(test)
            box.addLayout(line)
        note=label('Fall sound after 0.4 s at 60° or more. IMU leveling can stay off.','muted')
        def refresh(state):
            if self.audio_error:
                note.setText('Audio unavailable. '+self.audio_error[:95])
            elif self.connected:
                tilt=state.get('imu',{}).get('gravity_tilt_deg')
                imu=state.get('imu',{})
                status=f'{tilt:.1f} deg' if tilt is not None else imu.get('state','no reading')
                if tilt is None and status=='ready':status='no gravity data (check Pi update)'
                tracking=state.get('tracking',{})
                joint=(tracking.get('fault') or tracking.get('warning') or tracking.get('limiting_joint')
                       or next(iter(tracking.get('suspected_stalls',[])),None) or tracking.get('recent_alert'))
                feedback=sum(v.get('age_ms',9999)<800 for v in tracking.get('samples',{}).values())
                detail=joint.upper() if joint else f'{feedback}/8 fresh' if tracking else 'unavailable'
                mode='Armed' if state.get('armed') else 'Disarmed'
                note.setText(f'{mode}   Tilt {status}   Tracking {detail}')
            else:
                note.setText('Connect to check tilt and stall detection.')
        refresh(getattr(self,'telemetry',{}))
        self.backend.telemetry.connect(refresh)
        panel.finished.connect(lambda _:self.backend.telemetry.disconnect(refresh))
        note.setWordWrap(True);box.addWidget(note)
        def save():
            values={k:v.isChecked() if isinstance(v,QCheckBox) else v.value() for k,v in fields.items()}
            self.audio.silence()
            self.audio.settings=values
            self.refresh_audio_button()
            try:self.save('audio.json',values)
            except OSError:self.message('Audio settings changed for this session only.')
            panel.accept()
        def mute():
            fields['enabled'].setChecked(False)
            save()
        panel.actions.addWidget(button('Mute all',mute))
        panel.actions.addWidget(button('Save',save,'primary'))
        panel.finished.connect(lambda _:self.audio.mixer and self.audio.mixer.stop_preview())
        panel.open()

    def pneumatics_dialog(self):
        panel,box=self.dialog('Manual pneumatics')
        box.addLayout(row(button('Pump on',lambda:self.send('pump',{'enabled':True})),button('Pump off',lambda:self.send('pump',{'enabled':False}))))
        box.addLayout(row(button('Valve on',lambda:self.send('valve',{'enabled':True})),button('Valve off',lambda:self.send('valve',{'enabled':False}))))
        panel.open()

    def set_hold(self,held):
        if self.motion_change_pending():
            self.reset_input();return
        self.held=held
        if held:self.inhibit=False
        else:self.stop_motion()
    def switch_touch_mode(self):
        self.stop_motion()
        self.touch_mode.setText('Touch: Arm' if self.touch_mode.isChecked() else 'Touch: Drive')

    def show_drive(self,axes):
        self.move_pad.show_axes(axes)
        x,y,_,_=axes
        state=getattr(self,'telemetry',{})
        gait=next((g for g in self.gaits if g['id']==state.get('gait')), {})
        meta=gait.get('metadata',{})
        if state.get('pivot_id'):
            if not (x and y and abs(abs(x)-abs(y))<.10):
                self.preview_turn=abs(x)>abs(y)
            if self.preview_turn:y=0.
            else:x=0.
        elif meta.get('allow_turning') is False:
            x=0.
        elif meta.get('pivot_direction') and x:
            y=0.
        turning=abs(x)>abs(y)
        strength=min(1.,abs(x)+abs(y))
        direction=('Right' if x>0 else 'Left') if turning else ('Reverse' if y>0 else 'Forward')
        self.direction_label.setText(direction if strength else 'Stick')
        self.stick_value.setText(f'{strength:.0%}')
        cap=state.get('gait_speed_scale')
        if turning:cap=state.get('turn_speed_scale',cap)
        request=1. if strength and gait and 'trajectory' not in gait else strength
        self.requested_value.setText(f'{request*cap:.1%}' if cap is not None else '—')

    def pad_changed(self,which,x,y,held):
        if which=='move':self.touch_move=(x,y)
        else:self.touch_arm=(x,y)
        self.show_drive(self.touch_move+self.touch_arm)
    def build_paths(self):
        page=QWidget();body=QHBoxLayout(page);body.setContentsMargins(0,0,0,0);body.setSpacing(16)
        left,box=card();box.addWidget(label('Movement path','heading'));self.step_list=QListWidget();self.step_list.setStyleSheet('QListWidget{background:#192127;border:0;} QListWidget::item{padding:10px;border-radius:12px;} QListWidget::item:selected{background:#344c5b;}');box.addWidget(self.step_list,1)
        box.addLayout(row(button('Add step',self.add_step_dialog),button('Edit',self.edit_step_dialog),button('Remove',self.remove_step)))
        box.addLayout(row(button('↑',lambda:self.move_step(-1)),button('↓',lambda:self.move_step(1)),button('Run path',self.run_path,'primary'),button('Cancel',lambda:self.send('disarm'))));body.addWidget(left,3)
        right,box=card();box.addWidget(label('Saved paths','heading'));self.path_name=QLineEdit('Pick and return');box.addWidget(self.path_name);self.saved_choice=InlineChoice(self);box.addWidget(self.saved_choice)
        box.addLayout(row(button('Save',self.save_path,'primary'),button('Load',self.load_path)));box.addLayout(row(button('Import',self.import_path),button('Export',self.export_path)));box.addWidget(button('Delete saved path',self.delete_path));box.addStretch()
        hint=label('Cycles repeat the selected gait. Wait uses seconds. Keep the app active while a path runs.','muted');hint.setWordWrap(True);box.addWidget(hint);body.addWidget(right,2);self.pages.addWidget(page)
    def validate_steps(self,steps):
        if not isinstance(steps,list) or not 1<=len(steps)<=200:raise ValueError('Use 1–200 path steps')
        for s in steps:
            if s.get('command') not in ('forward','backward','left','right','grab','release','wait') or not isinstance(s.get('cycles'),(int,float)) or not 0<s['cycles']<=1000:raise ValueError('Invalid path step')
        return steps
    def render_steps(self):
        selected=self.step_list.currentRow();self.step_list.clear()
        for i,s in enumerate(self.steps):self.step_list.addItem(f"{i+1:02d}   {s['command'].capitalize()}     {s['cycles']:g} {'s' if s['command']=='wait' else 'cycles'}")
        if self.steps:self.step_list.setCurrentRow(min(max(selected,0),len(self.steps)-1))
    def step_dialog(self,index=None):
        d,box=self.dialog('Edit step' if index is not None else 'Add step');choice=InlineChoice(self)
        for c in ('forward','backward','left','right','grab','release','wait'):choice.addItem(c.capitalize(),c)
        value=number(10,.1,1000,1)
        if index is not None:choice.setCurrentIndex(choice.findData(self.steps[index]['command']));value.setValue(self.steps[index]['cycles'])
        box.addWidget(choice);box.addLayout(row(label('Cycles / wait seconds'),value))
        def save():
            step={'command':choice.currentData(),'cycles':value.value()}
            if index is None:self.steps.append(step)
            else:self.steps[index]=step
            self.render_steps();d.accept()
        d.actions.addWidget(button('Save step',save,'primary'));d.open()
    def add_step_dialog(self):self.step_dialog()
    def edit_step_dialog(self):
        if self.step_list.currentRow()>=0:self.step_dialog(self.step_list.currentRow())
    def remove_step(self):
        i=self.step_list.currentRow()
        if i>=0:self.steps.pop(i);self.render_steps()
    def move_step(self,delta):
        i=self.step_list.currentRow();j=i+delta
        if 0<=i<len(self.steps) and 0<=j<len(self.steps):self.steps[i],self.steps[j]=self.steps[j],self.steps[i];self.render_steps();self.step_list.setCurrentRow(j)
    def run_path(self):
        try:self.send('script',{'steps':self.validate_steps(self.steps)})
        except ValueError as exc:self.message(exc)
    def render_saved(self):
        self.saved_choice.clear()
        for name in self.paths:self.saved_choice.addItem(name,name)
    def save_path(self):
        try:
            name=self.path_name.text().strip()
            if not name:raise ValueError('Enter a path name')
            self.paths[name]=json.loads(json.dumps(self.validate_steps(self.steps)));self.save('paths.json',self.paths);self.render_saved();self.message('Path saved')
        except (ValueError,OSError) as exc:self.message(exc)
    def load_path(self):
        name=self.saved_choice.currentData()
        if name in self.paths:self.steps=json.loads(json.dumps(self.paths[name]));self.path_name.setText(name);self.render_steps()
    def delete_path(self):
        name=self.saved_choice.currentData()
        if name in self.paths:del self.paths[name];self.save('paths.json',self.paths);self.render_saved()
    def import_path(self):
        path,_=QFileDialog.getOpenFileName(self,'Import path','','JSON (*.json)')
        if path:
            try:
                if Path(path).stat().st_size>50000:raise ValueError('Path file exceeds 50 KB')
                data=json.loads(Path(path).read_text());self.steps=self.validate_steps(data['steps']);self.path_name.setText(str(data.get('name','Imported path')));self.render_steps()
            except (ValueError,OSError,KeyError) as exc:self.message(exc)
    def export_path(self):
        path,_=QFileDialog.getSaveFileName(self,'Export path','me193-path.json','JSON (*.json)')
        if path:
            try:Path(path).write_text(json.dumps({'name':self.path_name.text(),'steps':self.validate_steps(self.steps)},indent=2),encoding='utf-8');self.message('Path exported')
            except (OSError,ValueError) as exc:self.message(exc)
    def build_beacons(self):
        page=QWidget();body=QHBoxLayout(page);body.setContentsMargins(0,0,0,0);body.setSpacing(16)
        signals,box=card();self.visibility=label('0 visible','heading');box.addLayout(row(self.visibility,button('Scan',lambda:self.send('ble_mode',{'mode':'scan'}))))
        self.beacon_rows=[]
        for _ in range(6):
            group=QWidget();group.setObjectName('transparent');line=QHBoxLayout(group);line.setContentsMargins(0,0,0,0)
            name=button('1');name.setFixedWidth(74);name.setStyleSheet('padding:5px;min-height:26px;');signal=QProgressBar();signal.setRange(0,100);signal.setTextVisible(False);value=label('—','muted');value.setMinimumWidth(100);value.setAlignment(Qt.AlignRight|Qt.AlignVCenter)
            line.addWidget(name);line.addWidget(signal,1);line.addWidget(value);box.addWidget(group);self.beacon_rows.append((group,name,signal,value))
        box.addStretch();self.beacon_pager=label('1 / 1','muted');box.addLayout(row(button('‹',lambda:self.change_beacon_page(-1)),self.beacon_pager,button('›',lambda:self.change_beacon_page(1))));box.addWidget(button('Stop scanning',lambda:self.send('ble_mode',{'mode':'off'})));body.addWidget(signals,1)
        map_card,box=card();box.addLayout(row(label('Workspace','heading'),button('Edit',self.anchor_dialog)));self.beacon_map=BeaconMap(self);box.addWidget(self.beacon_map,1)
        self.ble_status=label('ME134 FIS + iBeacon scanning','muted');self.ble_status.setWordWrap(True);box.addWidget(self.ble_status);hint=label('Anchor layout only. RSSI navigation and reverse BLE are not enabled on this uncalibrated robot.','muted');hint.setWordWrap(True);box.addWidget(hint);body.addWidget(map_card,1);self.pages.addWidget(page);self.render_beacons()
    def change_beacon_page(self,delta):self.beacon_page=max(0,min((len(self.beacons)-1)//6,self.beacon_page+delta));self.render_beacons()
    def render_beacons(self):
        self.visibility.setText(f'{len(self.beacons)} visible');self.beacon_pager.setText(f'{self.beacon_page+1} / {max(1,(len(self.beacons)+5)//6)}')
        for i,(group,name,signal,value) in enumerate(self.beacon_rows):
            index=self.beacon_page*6+i;group.setVisible(index<len(self.beacons))
            if index<len(self.beacons):
                d=self.beacons[index];name.setText(str(d.get('id',index+1)));rssi=d.get('rssi',-100);signal.setValue(max(0,min(100,int((rssi+100)*2))));value.setText(f'{rssi:.0f} dBm')
        self.beacon_map.update() if hasattr(self,'beacon_map') else None
    def anchor_dialog(self):
        d,box=self.dialog('Beacon position');identity=number(1,1,16);x=number(0,0,100,2);y=number(0,0,100,2);box.addLayout(row(label('Beacon ID'),identity));box.addLayout(row(label('X · m'),x,label('Y · m'),y))
        def save():self.anchors[str(identity.value())]={'x':x.value(),'y':y.value()};self.save('anchors.json',self.anchors);self.beacon_map.update();d.accept()
        def remove():self.anchors.pop(str(identity.value()),None);self.save('anchors.json',self.anchors);self.beacon_map.update();d.accept()
        d.actions.addWidget(button('Remove',remove));d.actions.addWidget(button('Save',save,'primary'));d.open()
    def build_system(self):
        page=QWidget();body=QHBoxLayout(page);body.setContentsMargins(0,0,0,0);body.setSpacing(16)
        left,box=card();box.addWidget(label('Robot','heading'));self.ip=QLineEdit(getattr(self.backend,'host',self.prefs.get('ip','127.0.0.1')));self.port=number(getattr(self.backend,'port',self.prefs.get('port',19300)),1,65535);box.addLayout(row(self.ip,self.port));self.token=QLineEdit(getattr(self.backend,'token',os.environ.get('ME193_TOKEN','')));self.token.setEchoMode(QLineEdit.Password);self.token.setPlaceholderText('Pairing token · ME193_TOKEN');box.addWidget(self.token);box.addWidget(button('Connect',self.connect_robot,'primary'));self.demo_mode_button=button('Switch demo to motor setup',self.switch_demo_mode);self.demo_mode_button.setVisible(bool(self.config.get('_demo')));box.addWidget(self.demo_mode_button);box.addLayout(row(button('Reset E-stop',lambda:self.send('reset_estop')),button('Disarm',lambda:self.send('disarm'))));box.addStretch();box.addWidget(button('Assign motors',self.setup_dialog));box.addLayout(row(button('Calibrate joints',self.calibration_dialog),button('Foot trims',self.trim_dialog)));box.addLayout(row(button('Servo diagnostics',self.diagnostics_dialog),button('Arm travel',self.arm_travel_dialog)));self.tracking_choice=InlineChoice(self)
        for mode in ('warning','stop','adaptive','strict'):
            self.tracking_choice.addItem('Watchdog: '+mode.capitalize(),mode)
        self.tracking_choice.setEnabled(False)
        self.tracking_choice.setText('Watchdog unavailable')
        self.tracking_choice.currentIndexChanged.connect(self.change_tracking_mode)
        box.addLayout(row(button('Telemetry',self.telemetry_dialog),self.tracking_choice));body.addWidget(left,1)
        box.addLayout(row(button('Pair over SSH',self.ssh_pair_dialog),button('Forget token',self.forget_token)))
        right,box=card();box.addWidget(label('Updates','heading'));self.repository=QLineEdit(self.prefs.get('repository','maevebaksa/ME193'));box.addWidget(self.repository);box.addWidget(button('Download latest gaits',self.download_gaits,'primary'));self.auto_gaits=QCheckBox('Check gaits every 10 minutes');self.auto_gaits.setChecked(bool(self.prefs.get('auto_gaits',False)));box.addWidget(self.auto_gaits);box.addWidget(button('Reload gait library',self.reload_gaits));hint=label('Choosing a gait while armed runs one cycle. Downloads never start motion.','muted');hint.setWordWrap(True);box.addWidget(hint);box.addStretch();self.application_update_button=button('Update application',self.application_update);box.addWidget(self.application_update_button);box.addLayout(row(button('Update Pi',lambda:self.ssh_pair_dialog(update_pi=True)),button('Pi Wi-Fi',lambda:self.ssh_pair_dialog(wifi=True))));box.addWidget(button('Exit',self.close));body.addWidget(right,1);self.pages.addWidget(page)
    def wifi_changed(self, ssid):
        if self.updating or getattr(self, 'ssh_busy', False):
            return
        if ssid != self.direct_ssid:
            known = self.load('wifi.json', {}).get('ssid')
            self.reset_input()
            self.backend.network_changed()
            if ssid:
                if self.normal_endpoint is None:
                    self.normal_endpoint = (self.ip.text(), self.port.value(), self.token.text())
                self.ip.setText(DIRECT_IP)
                self.message('Direct Wi-Fi · ' + ssid + ' · temporary Pi address ' + DIRECT_IP)
            else:
                host, port, token = self.normal_endpoint
                self.ip.setText(host)
                self.port.setValue(port)
                self.token.setText(token)
                self.normal_endpoint = None
                self.message('Restored saved Pi address ' + host)
            self.ip.setReadOnly(bool(ssid))
            self.direct_ssid = ssid
            if getattr(self, 'ssh_panel', None):
                self.ssh_panel.reject()
            self.wifi_retries = self.WIFI_ATTEMPTS
            if ssid and ssid != known:
                self.wifi_retries = 0
                self.message('Unrecognized Pi hotspot. Verify the network before pressing Connect.')
        if self.connected:
            self.wifi_retries = 0
        if self.wifi_retries and self.token.text() and not self.overlays:
            self.wifi_retries -= 1
            self.backend.connect_robot(self.ip.text(), self.port.value(), self.token.text())

    def connect_robot(self):
        if self.updating:return
        self.stop_motion();self.backend.connect_robot(self.ip.text().strip(),self.port.value(),self.token.text())
        if self.direct_ssid or self.ip.text().strip() == DIRECT_IP:return
        self.save('native.json',dict(ip=self.ip.text().strip(),port=self.port.value(),repository=self.repository.text().strip(),auto_gaits=self.auto_gaits.isChecked()))
    def forget_token(self):
        try:forget_pairing(self.config_dir)
        except OSError:self.message('Could not remove saved pairing. Check the state folder permissions.');return
        if self.normal_endpoint:
            self.normal_endpoint = (*self.normal_endpoint[:2], '')
        self.token.clear();self.message('Saved pairing removed. Current connection remains active until disconnected or the app closes.')
    def ssh_pair_dialog(self,update_pi=False,wifi=False,imu=False):
        if self.updating:self.message('Wait for the application update to finish.');return
        if getattr(self,'ssh_busy',False):self.message('Wait for the current SSH pairing attempt to finish.');return
        if self.config.get('_demo'):self.message('SSH pairing is for the real robot.');return
        if self.connected and not (update_pi or wifi or imu):self.message('Restart the controller before pairing a different robot.');return
        self.ssh_is_imu=imu
        self.ssh_is_wifi=wifi
        self.ssh_is_update=update_pi
        d,box=self.dialog('Inverted IMU setup' if imu else 'Pi Wi-Fi' if wifi else 'Update Raspberry Pi' if update_pi else 'Pair with Raspberry Pi over SSH');self.ssh_panel=d
        self.ssh_host=QLineEdit(self.ip.text());self.ssh_user=QLineEdit();self.ssh_user.setPlaceholderText('Pi SSH username')
        self.ssh_password=QLineEdit();self.ssh_password.setEchoMode(QLineEdit.Password);self.ssh_password.setPlaceholderText('Pi SSH password (remembered locally)')
        self.ssh_port=number(22,1,65535)
        self.ssh_host.editingFinished.connect(self.restore_ssh_credentials)
        self.ssh_port.valueChanged.connect(self.restore_ssh_credentials)
        self.restore_ssh_credentials()
        box.addWidget(label('Pi address and SSH port'));box.addLayout(row(self.ssh_host,self.ssh_port));box.addWidget(self.ssh_user);box.addWidget(self.ssh_password)
        self.ssh_status=label('Updates software and corrected gaits; restarts the Pi service disarmed. SSH credentials are remembered locally.' if update_pi else 'The robot token will be saved only on this computer.','muted');self.ssh_status.setWordWrap(True);box.addWidget(self.ssh_status)
        self.ssh_trust=button('Trust this Pi & pair',lambda:self.start_ssh_pair(self.ssh_fingerprint),'primary');self.ssh_trust.hide()
        self.ssh_fetch=button('Update Pi' if update_pi else 'Get token',self.start_ssh_pair,'primary');d.actions.addWidget(self.ssh_fetch);d.actions.addWidget(self.ssh_trust)
        if imu:
            self.ssh_host.setReadOnly(True)
            self.ssh_status.setText('LSM6DSOX mounted upside down, +X toward arm. Support the robot and keep it level. Setup disarms, enables I2C, grants the Pi user I2C access if needed and restarts with correction off. Update Pi first for the built-in driver.')
            self.ssh_fetch.setText('Configure IMU')
        if wifi:
            self.ssh_status.setText('Show and save the hotspot name before leaving router range. Switching Wi-Fi disconnects the Pi. Join the new network on the Deck afterward.')
            self.wifi_name = QLineEdit()
            self.wifi_name.setPlaceholderText('New router SSID')
            self.wifi_key = QLineEdit()
            self.wifi_key.setPlaceholderText('WPA2 Personal passphrase')
            self.wifi_key.setEchoMode(QLineEdit.Password)
            box.addWidget(button('Show hotspot details', lambda: self.start_ssh_pair('details')))
            box.addWidget(self.wifi_name)
            box.addWidget(self.wifi_key)
            if self.direct_ssid:
                box.addWidget(button('Retry saved Wi-Fi', lambda: self.start_ssh_pair('retry')))
            self.ssh_fetch.setText('Switch Wi-Fi')
            d.finished.connect(lambda _: self.wifi_key.clear())
        password_field=self.ssh_password
        def closed(_):
            password_field.clear();self.ssh_panel=None;self.pending_ssh_credentials=None
        d.actions.addWidget(button('Forget SSH password',self.forget_ssh_password))
        d.finished.connect(closed);d.open()
    def restore_ssh_credentials(self,*_):
        saved=load_ssh_credentials(self.config_dir,self.ssh_host.text(),self.ssh_port.value())
        if not saved and (self.ssh_is_wifi or self.ssh_is_imu) and self.normal_endpoint and self.ssh_host.text() == DIRECT_IP:
            saved=load_ssh_credentials(self.config_dir,self.normal_endpoint[0],self.ssh_port.value())
        self.ssh_user.setText(saved.get('username',''));self.ssh_password.setText(saved.get('password',''))
    def forget_ssh_password(self):
        try:forget_ssh_credentials(self.config_dir,self.ssh_host.text(),self.ssh_port.value())
        except OSError:self.ssh_status.setText('Could not remove saved SSH credentials.');return
        self.ssh_password.clear();self.pending_ssh_credentials=None;self.ssh_status.setText('Saved SSH credentials removed for this Pi.')
    def remember_ssh_credentials(self):
        pending=getattr(self,'pending_ssh_credentials',None)
        if pending:
            save_ssh_credentials(self.config_dir,*pending)
            self.pending_ssh_credentials=None
    def start_ssh_pair(self,fingerprint=None):
        # Qt clicked(bool) may supply False; only an explicit fingerprint is trusted.
        fingerprint=fingerprint if isinstance(fingerprint,str) else None
        if getattr(self,'ssh_busy',False):return
        if self.ssh_is_wifi and fingerprint != 'details':
            if getattr(self, 'telemetry', {}).get('armed') and self.connected:
                self.ssh_status.setText('Disarm the robot before switching networks.');return
            if fingerprint != 'retry' and (not self.wifi_name.text() or not self.wifi_key.text()):
                self.ssh_status.setText('Enter the network name and passphrase.');return
        host=self.ssh_host.text().strip();user=self.ssh_user.text().strip()
        if not host or not user:self.ssh_status.setText('Enter the Pi address and SSH username.');return
        self.ssh_fetch.setEnabled(False);self.ssh_trust.setEnabled(False)
        self.ssh_host.setEnabled(False);self.ssh_user.setEnabled(False);self.ssh_port.setEnabled(False)
        self.ssh_status.setText('Connecting securely to the Pi...')
        self.pending_ssh_credentials=(host,self.ssh_port.value(),user,self.ssh_password.text())
        self.ssh_busy=True
        if self.ssh_is_wifi:
            request = {} if fingerprint == 'details' else dict(ssid=self.wifi_name.text(), key=self.wifi_key.text())
            if fingerprint == 'retry':request = {'retry':True}
            self.wifi_key.clear()
            if not self.backend.wifi_pi(host,user,self.ssh_password.text(),self.config_dir,self.ssh_port.value(),request):
                self.on_failed('wifi_pi','Wait for the current operation to finish.')
            return
        if self.ssh_is_update or self.ssh_is_imu:
            self.updating=True;self.application_update_button.setEnabled(False)
            options={'imu_setup':True} if self.ssh_is_imu else {}
            if not self.backend.update_pi(host,user,self.ssh_password.text(),self.config_dir,self.ssh_port.value(),**options):
                self.on_failed('pi_update','Pi update could not start; wait for any current operation to finish.')
            self.ssh_password.clear()
            return
        if not self.backend.pair_ssh(host,user,self.ssh_password.text(),self.config_dir,self.ssh_port.value(),fingerprint):
            self.on_failed('ssh_pair','Pairing is busy. Try again.')
    def switch_demo_mode(self):
        if not self.config.get('_demo'):return
        self.stop_motion()
        setup=not getattr(self,'telemetry',{}).get('setup',{}).get('enabled',False)
        self.message('Restarting demo simulator in '+('motor setup' if setup else 'Drive')+' mode...')
        self.backend.switch_demo_mode(setup)
    def application_update(self):
        if self.updating:return
        self.stop_motion();self.updating=True;self.application_update_button.setEnabled(False)
        self.message('Updating application... It will restart automatically when ready.')
        if not self.backend.update_software():
            self.updating=False;self.application_update_button.setEnabled(True)
    def restart_after_update(self):
        self.audio.silence()
        self.timer.stop();self.heartbeat.stop();self.update_timer.stop()
        QApplication.instance().exit(42)
    def download_gaits(self):self.backend.download_gaits(self.repository.text().strip(),self.gait_dir,self.config['model_id'])
    def auto_update(self):
        if self.auto_gaits.isChecked():self.download_gaits()
    def reload_gaits(self):
        if self.config.get('model_id') == MODEL_ID:
            entries=list(fixed_foot_catalog(self.gait_dir,self.config))
        else:
            entries=[]
            seen=set()
            for path in sorted(self.gait_dir.glob('*.json')):
                try:
                    gait=validate_gait(json.loads(path.read_text(encoding='utf-8')))
                    if gait['id'] in seen or not compatible(gait,self.config):continue
                    seen.add(gait['id'])
                    entries.append((f"{len(entries)+1:02d}  {gait['name']}",gait))
                except (ValueError,OSError,KeyError,TypeError,AttributeError):continue
        if self.config.get('model_id')==MODEL_ID and self.available_gaits is not None:
            entries=[(title,g) for title,g in entries if g['id'] in self.available_gaits]
        self.gaits=[g for _,g in entries]
        self.gait_choice.blockSignals(True)
        self.gait_choice.clear()
        for title,gait in entries:self.gait_choice.addItem(title,gait['id'])
        self.gait_choice.blockSignals(False)
        self.sync_gait_choice()

    def sync_gait_choice(self):
        if self.pending_gait:return
        state=getattr(self,'telemetry',{})
        enabled=self.config.get('model_id')==MODEL_ID
        self.pivot_choice.setVisible(enabled)
        self.pivot_caption.setVisible(enabled)
        walk=next((g for g in self.gaits if g['id']==state.get('gait')),None)
        options=[('Use gait default',None)]
        for g in self.gaits:
            if can_pair(walk,g):
                options.append((self.gait_choice.items[self.gait_choice.findData(g['id'])][0],g['id']))
        split=enabled and 'right_pivot_id' in state
        self.pivot_caption.setText('Left turn' if split else 'Left / right')
        self.right_pivot_caption.setVisible(split)
        self.right_pivot_choice.setVisible(split)
        for choice,key,items in (
                (self.pivot_choice,'pivot_id',options),
                (self.right_pivot_choice,'right_pivot_id',[('Same as left',None),*options[1:]])):
            choice.blockSignals(True)
            items=[(title.replace('Inverted ', ''),gid) for title,gid in items]
            if choice.items!=items:
                choice.clear()
                for title,gid in items:
                    choice.addItem(title,gid)
            choice.setCurrentIndex(max(0,choice.findData(state.get(key))))
            choice.blockSignals(False)
            available=key=='pivot_id' or bool(state.get('pivot_id'))
            choice.setEnabled(available and len(items)>1 and key in state and not self.motion_change_pending())
        index=self.gait_choice.findData(state.get('gait'))
        if index<0:
            if self.config.get('model_id') == MODEL_ID or 'gait' in state:
                self.gait_choice.index=-1
                self.gait_choice.setText('Choose gait')
            return
        if index!=self.gait_choice.index or self.gait_choice.text()=='Switching...':
            self.gait_choice.blockSignals(True)
            self.gait_choice.setCurrentIndex(index)
            self.gait_choice.blockSignals(False)

    def select_gait(self,pivot_edit=False):
        gait=next((g for g in self.gaits if g['id']==self.gait_choice.currentData()),None)
        if not gait or self.motion_change_pending():return
        if self.config.get('model_id') == MODEL_ID:
            state=getattr(self,'telemetry',{})
            if not self.connected or not self.active or self.updating or self.page!=0:
                self.sync_gait_choice();self.message('Connect on Drive before choosing a gait.');return
            pivot=next((g for g in self.gaits if g['id']==self.pivot_choice.currentData()),None)
            if not can_pair(gait,pivot):
                pivot=None
            right=next((g for g in self.gaits if g['id']==self.right_pivot_choice.currentData()),None)
            if not pivot or not can_pair(gait,right) or 'right_pivot_id' not in state:
                right=None
            self.pending_right_pivot=right['id'] if right else None
            self.right_pivot_choice.setEnabled(False)
            self.pending_pivot=pivot['id'] if pivot else None
            self.pivot_choice.setEnabled(False)
            self.pending_gait=gait['id']
            self.gait_switch_stage='running';self.gait_switch_deadline=time.monotonic()+5
            self.reset_input();self.gait_choice.setEnabled(False);self.apply_speed_button.setEnabled(False)
            self.gait_choice.setText('Switching...')
            payload=dict(id=gait['id'],fingerprint=fingerprint(gait),run=state.get('armed') is True and gait['id'] not in INVERTED_IDS)
            if pivot_edit or pivot:
                payload['run']=False
            if pivot:
                payload.update(pivot_id=pivot['id'],pivot_fingerprint=fingerprint(pivot))
            if right:
                payload.update(right_pivot_id=right['id'],right_pivot_fingerprint=fingerprint(right))
            if not self.send('gait_run',payload) and self.pending_gait:
                self.on_failed('gait_run','Could not switch gait.')
            return
        self.pending_gait=gait['id'];self.pending_gait_definition=gait
        self.gait_switch_stage='stopping';self.gait_switch_deadline=time.monotonic()+15
        self.reset_input();self.gait_choice.setEnabled(False);self.apply_speed_button.setEnabled(False)
        self.message('Pausing motion to switch gait…')
        # Neutral manual uses the urgent lane: wait for its ACK before queuing upload.
        if not self.send('manual',dict(forward=0,turn=0,arm_x=0,arm_y=0)) and self.pending_gait:
            self.on_failed('gait_select','Could not pause motion for gait switch. Release L1 and retry.')
    def speed_edited(self, index):
        self.speed_dirty=True
        self.speed_label.show()

    def apply_speed(self):
        if self.motion_change_pending():return
        self.pending_speed=float(self.speed_choice.currentData())
        self.pending_turn_speed=self.turn_speed_choice.currentData() if self.turn_speed_choice.isEnabled() else None
        self.speed_choice.setEnabled(False)
        self.turn_speed_choice.setEnabled(False)
        self.gait_switch_stage='speed-stopping';self.gait_switch_deadline=time.monotonic()+15
        self.reset_input();self.gait_choice.setEnabled(False);self.apply_speed_button.setEnabled(False)
        self.message('Pausing motion to change speed…')
        if not self.send('manual',dict(forward=0,turn=0,arm_x=0,arm_y=0)) and self.motion_change_pending():
            self.on_failed('gait_speed','Could not pause motion for speed change. Release L1 and retry.')
    def finish_gait_switch(self):
        self.pending_pivot=None
        self.pending_right_pivot=None
        self.pending_turn_speed=None
        self.speed_choice.setEnabled(True)
        self.turn_speed_choice.setEnabled('turn_speed_scale' in getattr(self,'telemetry',{}))
        self.pending_gait=None;self.pending_speed=None;self.gait_switch_stage=None;self.gait_switch_deadline=0.
        self.reset_input();self.gait_choice.setEnabled(True);self.apply_speed_button.setEnabled(True)
        self.sync_gait_choice()

    def render_tracking_mode(self,tracking):
        index=self.tracking_choice.findData(tracking.get('mode'))
        self.tracking_choice.setEnabled(self.connected and index>=0 and not tracking.get('fault'))
        if index<0:
            self.tracking_choice.setText('Watchdog unavailable')
        else:
            self.tracking_choice.blockSignals(True)
            self.tracking_choice.setCurrentIndex(index)
            self.tracking_choice.blockSignals(False)

    def change_tracking_mode(self,index):
        mode=self.tracking_choice.currentData()
        state=getattr(self,'telemetry',{}).get('tracking',{})
        self.render_tracking_mode(state)
        if mode!=state.get('mode'):
            self.send('tracking_mode',{'mode':mode})

    def telemetry_dialog(self):
        d,box=self.dialog('Robot telemetry')
        samples=getattr(self,'telemetry',{}).get('tracking',{}).get('samples',{})
        for leg in ('fr','fl'):
            peak=samples.get(leg+'_knee',{}).get('peak_excess_deg')
            if peak is not None:
                box.addWidget(label(f'{leg.upper()} knee peak excess  {peak:.1f} deg'))
        text=QPlainTextEdit();text.setReadOnly(True);text.setPlainText(json.dumps(getattr(self,'telemetry',{}),indent=2));text.setMinimumHeight(250);box.addWidget(text);d.open()
    def diagnostics_dialog(self):
        electrical=self.config.get('model_id') in ('me193-hardware-forward120-v1','me193-hardware-outward120-v2')
        d,box=self.dialog('Individual servo positioning');enable=QCheckBox('Enable manual positioning');box.addWidget(enable)
        hint=label('Servo degrees: 0–240. The robot must be armed.' if electrical else 'The robot must be armed. Positions are radians around the configured neutral.','muted');hint.setWordWrap(True);box.addWidget(hint)
        for joint,settings in self.config['joints'].items():
            settings=dict(settings)
            value=number(settings['zero_deg'],0,240,1) if electrical else number(0,settings['min_rad'],settings['max_rad'],3)
            value.setSingleStep(1 if electrical else .01)
            def move(joint=joint,value=value):
                settings=self.config['joints'][joint]
                target=value.value()
                if electrical:
                    target=math.radians((target-settings['zero_deg'])/settings['direction'])
                    target=max(settings['min_rad'],min(settings['max_rad'],target))
                if enable.isChecked():self.send('servo',{'joint':joint,'position_rad':target})
                else:self.message('Enable manual positioning first')
            box.addLayout(row(label(joint_title(joint)),value,button('Send',move)))
        d.open()
    def arm_travel_dialog(self):
        state=getattr(self,'telemetry',{})
        limits=state.get('arm_limits_deg')
        if not self.connected or not limits:
            self.message('Connect to an updated Pi to adjust arm travel.')
            return
        panel,box=self.dialog('Arm travel')
        hint=label('Degrees from calibrated center. Disarm to save. Tighter calibrated limits still apply.','muted')
        hint.setWordWrap(True)
        box.addWidget(hint)
        fields={}
        for name,title,sides in [('arm_l','Shoulder',('Min / Left','Max / Right')),
                                 ('arm_r','Elbow',('Min / Down','Max / Up'))]:
            box.addWidget(label(title,'heading'))
            fields[name]=[]
            for index,side in enumerate(sides):
                field=number(limits[name][index],0 if index else -90,90 if index else 0)
                field.setSuffix(' deg')
                field.setButtonSymbols(field.ButtonSymbols.NoButtons)
                fields[name].append(field)
                box.addLayout(row(label(side),button('-5',lambda f=field:f.stepBy(-5)),
                                  button('-1',field.stepDown),field,button('+1',field.stepUp),
                                  button('+5',lambda f=field:f.stepBy(5))))
        def defaults():
            for name,pair in fields.items():
                for field,value in zip(pair,ARM_DEFAULTS[name]):
                    field.setValue(value)
        def save():
            if getattr(self,'telemetry',{}).get('armed'):
                hint.setText('Disarm the robot before saving arm travel.')
                return
            values={name:[f.value() for f in pair] for name,pair in fields.items()}
            if self.send('arm_limits_deg',values):
                panel.accept()
        panel.actions.addWidget(button('Defaults',defaults))
        panel.actions.addWidget(button('Save',save,'primary'))
        panel.open()

    def trim_dialog(self):
        saved=getattr(self,'telemetry',{}).get('foot_lift_mm')
        if saved is None or self.config.get('model_id') != MODEL_ID:
            self.message('Connect to an updated outward120 Pi to adjust foot trims.');return
        panel,box=self.dialog('Foot trims (mm)')
        hint=label('Positive lifts the foot. Pause to save. For inverted gaits, FR is physical left. Support the robot and use Trot Stand.','muted')
        hint.setWordWrap(True);box.addWidget(hint)
        fields={}
        for leg in LEGS:
            field=number(saved.get(leg,0),-5,5,1)
            field.setSingleStep(.5)
            fields[leg]=field
            box.addLayout(row(label(joint_title(leg)),button('-0.5',field.stepDown),field,button('+0.5',field.stepUp)))
        def save():
            if self.send('foot_lift_mm',{leg:field.value() for leg,field in fields.items()}):
                panel.accept()
        box.addWidget(button('Save foot trims',save,'primary'))
        panel.open()
    def calibration_dialog(self):
        d,body=self.dialog('Calibrate joints');self.calibration_panel=d
        self.calibration_pending=False
        self.calibration_confirmation=None
        pages=QStackedWidget();pages.setObjectName('transparent')
        actions=QWidget();actions.setObjectName('transparent')
        box=QVBoxLayout(actions);box.setContentsMargins(0,0,0,0);box.setSpacing(12)
        pages.addWidget(actions)
        pages.addWidget(self.offset_table())
        toggle=button('Show offsets');toggle.setCheckable(True)
        toggle.toggled.connect(lambda show:pages.setCurrentIndex(int(show)))
        toggle.toggled.connect(lambda show:toggle.setText('Back to calibration' if show else 'Show offsets'))
        body.addWidget(toggle);body.addWidget(pages)
        hint=label('Support the robot. For manual calibration only, release all motors, straighten all ten joints by hand, then save.','muted');hint.setWordWrap(True);box.addWidget(hint)
        self.calibration_release_button=button('Release all motors',self.calibration_release)
        box.addWidget(self.calibration_release_button)
        self.calibration_capture_button=button('Save all straight positions',self.calibration_capture)
        self.calibration_capture_button.setEnabled(False);box.addWidget(self.calibration_capture_button)
        self.calibration_reset_button=button('Reset leg offsets to 0°',self.confirm_leg_reset)
        self.calibration_move_button=button('Move all 10 servos to 120°',self.confirm_move_all)
        box.addWidget(self.calibration_reset_button)
        box.addWidget(self.calibration_move_button)
        self.calibration_result=''
        self.calibration_feedback=label('','muted');self.calibration_feedback.setWordWrap(True);box.addWidget(self.calibration_feedback)
        self.render_calibration(getattr(self,'telemetry',{}));d.open()
    def offset_table(self):
        table=QWidget();table.setObjectName('transparent')
        grid=QGridLayout(table);grid.setContentsMargins(0,0,0,0)
        for column,title in enumerate(('Joint','ID','Saved center','Offset vs 120°')):
            grid.addWidget(label(title,'muted'),0,column)
        self.offset_rows={}
        for index,name in enumerate(LOGICAL_SERVO_IDS,1):
            grid.addWidget(label(joint_title(name)),index,0)
            cells=label('—'),label('—'),label('—','notice')
            for column,cell in enumerate(cells,1):grid.addWidget(cell,index,column)
            self.offset_rows[name]=cells
        return table
    def render_offsets(self,assignments):
        for name,(servo_id,center,offset) in self.offset_rows.items():
            joint=assignments.get(name,{})
            value=joint.get('zero_deg')
            servo_id.setText(str(joint.get('id','—')))
            center.setText(f'{value:.2f}°' if value is not None else '—')
            offset.setText(f'{value-120:+.2f}°' if value is not None else '—')
    def send_calibration(self,kind,payload):
        if self.calibration_pending:return
        self.reset_input()
        self.calibration_pending=True
        self.calibration_result=''
        self.render_calibration(getattr(self,'telemetry',{}))
        if not self.send(kind,payload):
            self.calibration_pending=False
            self.render_calibration(getattr(self,'telemetry',{}))
    def calibration_release(self):
        self.send_calibration('servo_calibration_release',{})
    def calibration_capture(self):
        assignments=getattr(self,'telemetry',{}).get('setup',{}).get('assignments',{})
        if not self.calibration_capture_button.isEnabled() or len(assignments)!=10:
            self.message('Release all motors before saving straight positions.');return
        self.send_calibration('servo_calibration_capture_all',{'expected_zero_deg':{name:joint['zero_deg'] for name,joint in assignments.items()}})
    def confirm_leg_reset(self):
        assignments=self.telemetry['setup']['assignments']
        expected={name:assignments[name]['zero_deg'] for name in LEG_JOINTS}
        self.confirm_calibration(self.calibration_reset_button,
            'Replace all 8 hip and knee centers with 120°? This erases saved leg offsets. Arm offsets and foot trims stay unchanged. No motors will move.',
            'Confirm reset','servo_calibration_reset_legs',{'expected_zero_deg':expected})
    def confirm_move_all(self):
        self.confirm_calibration(self.calibration_move_button,
            'Support the body and clear all legs and the arm. All 10 servos will move to 120° over 3 seconds. Saved offsets stay unchanged.',
            'Confirm move','servo_calibration_move',{'joints':list(LOGICAL_SERVO_IDS),'raw_deg':120.})
    def confirm_calibration(self,source,description,action,kind,payload):
        panel,box=self.dialog(source.text())
        hint=label(description);hint.setWordWrap(True);box.addWidget(hint)
        def confirm():
            panel.accept()
            if source.isEnabled():self.send_calibration(kind,payload)
        panel.actions.addWidget(button('Cancel',panel.reject))
        panel.actions.addWidget(button(action,confirm,'primary'))
        self.calibration_confirmation=(panel,source)
        panel.open()
    def render_calibration(self,telemetry):
        if not hasattr(self,'calibration_panel') or self.calibration_panel.closed:return
        feedback=telemetry.get('calibration',{});pending=self.calibration_pending
        setup=telemetry.get('setup',{})
        assignments=setup.get('assignments',{})
        self.render_offsets(assignments)
        armed=telemetry.get('armed')
        released=bool(feedback.get('released')) and armed is False
        ready=(self.connected and not pending and not setup.get('enabled') and
               telemetry.get('bus_ready',True) and not feedback.get('busy'))
        script=telemetry.get('script',{})
        self.calibration_release_button.setEnabled(not pending)
        self.calibration_capture_button.setEnabled(ready and released and len(assignments)==10)
        self.calibration_reset_button.setEnabled(ready and armed is False and
            all('zero_deg' in assignments.get(name,{}) for name in LEG_JOINTS))
        self.calibration_move_button.setEnabled(ready and armed is True and not telemetry.get('estop')
            and not script.get('active') and not script.get('remaining') and set(assignments)==set(LOGICAL_SERVO_IDS))
        if self.calibration_confirmation:
            panel,source=self.calibration_confirmation
            if not panel.closed and not source.isEnabled():panel.reject()
        if not self.connected:status='Connect to the robot to see saved centers.'
        elif pending:status='Waiting for robot…'
        elif feedback.get('busy'):status='Moving to 120°. Keep clear.'
        elif self.calibration_result:status=self.calibration_result
        elif released and feedback.get('saved_all'):status=CALIBRATION_MESSAGES['servo_calibration_capture_all']
        elif released:status='Check motors move freely. Straighten all ten joints, then save.'
        else:status='Disarm to reset offsets. To move to 120°, arm in Drive and pause motion first.'
        self.calibration_feedback.setText(status)
    def center_trim_dialog(self):
        d,box=self.dialog('Servo center trim');self.trim_panel=d
        hint=label('Correct hub alignment without changing motor IDs. Disarm first. Saving changes the software center only; it does not move a motor.','muted');hint.setWordWrap(True);box.addWidget(hint)
        self.trim_joint=InlineChoice(self)
        for name in self.config['joints']:self.trim_joint.addItem(joint_title(name),name)
        box.addWidget(self.trim_joint)
        self.trim_offset=number(0,-120,120,1);self.trim_offset.setSingleStep(.1)
        box.addLayout(row(label('Offset from 120°'),self.trim_offset))
        self.trim_center_label=label('','muted');box.addWidget(self.trim_center_label)
        hint=label('Example: +2° makes joint zero command 122°. The sign follows servo angle, even for reversed joints. Existing custom centers are preserved until you save.','muted');hint.setWordWrap(True);box.addWidget(hint)
        box.addWidget(button('Reload current center',self.load_center_trim))
        box.addWidget(button('Reset offset to 0°',lambda:self.trim_offset.setValue(0)))
        box.addWidget(button('Save center — no movement',self.save_center_trim,'primary'))
        hint=label('Then use Servo diagnostics: arm and explicitly Send 0 radians to check alignment. Support the robot with the legs clear. Disarm before adjusting again.','muted');hint.setWordWrap(True);box.addWidget(hint)
        self.trim_joint.currentIndexChanged.connect(self.load_center_trim)
        self.trim_offset.valueChanged.connect(lambda value:self.trim_center_label.setText(f'New center: {120+value:.1f}°'))
        self.load_center_trim();d.open()
    def load_center_trim(self, _index=None):
        assignments=getattr(self,'telemetry',{}).get('setup',{}).get('assignments')
        name=self.trim_joint.currentData()
        if not assignments or name not in assignments:
            self.trim_expected=None;self.trim_center_label.setText('Connect and receive robot status before editing.');return
        self.trim_expected=assignments[name]['zero_deg']
        self.trim_offset.setValue(self.trim_expected-120)
        self.trim_center_label.setText(f'Current saved center: {self.trim_expected:.1f}°')
    def save_center_trim(self):
        if self.trim_expected is None:self.message('Connect, then reload the current center');return
        if getattr(self,'telemetry',{}).get('armed'):self.message('Disarm before changing a servo center');return
        self.send('servo_center',{'joint':self.trim_joint.currentData(),'zero_deg':120+self.trim_offset.value(),'expected_zero_deg':self.trim_expected})
    def setup_dialog(self):
        d,box=self.dialog('Assign motors');self.setup_panel=d
        hint=label('Support the robot. Scan, identify one motor, then assign its physical joint. Start the Pi service with --hardware --setup.','muted');hint.setWordWrap(True);box.addWidget(hint)
        self.motor_choice=InlineChoice(self);box.addLayout(row(button('1 · Scan',lambda:self.send('setup_scan',{})),self.motor_choice));box.addWidget(button('2 · Identify (+3° nudge)',self.identify_motor))
        self.assignment_choice=InlineChoice(self)
        for joint in self.config['joints']:self.assignment_choice.addItem(joint_title(joint),joint)
        box.addWidget(self.assignment_choice);self.new_motor_id=number(LOGICAL_SERVO_IDS.get(self.assignment_choice.currentData(),11),1,253);box.addLayout(row(label('New servo ID'),self.new_motor_id));box.addWidget(button('Program servo ID',self.readdress_motor));self.readdress_status=label('Programming changes the physical servo address. Identify before programming.','muted');self.readdress_status.setWordWrap(True);box.addWidget(self.readdress_status);self.zero_deg=number(120,0,240,1);self.direction=InlineChoice(self);self.direction.addItem('Normal +1',1);self.direction.addItem('Reversed −1',-1)
        box.addLayout(row(label('Neutral · degrees'),self.zero_deg));box.addWidget(self.direction);self.min_rad=number(-.5,-3.1416,3.1416,3);self.max_rad=number(.5,-3.1416,3.1416,3);box.addLayout(row(label('Minimum radians'),self.min_rad));box.addLayout(row(label('Maximum radians'),self.max_rad));box.addWidget(button('3 · Save assignment',self.assign_motor,'primary'))
        self.assignment_status=label('No scan yet','muted');self.assignment_status.setWordWrap(True);box.addWidget(self.assignment_status);confirmation=label('Verify all ten motor assignments, neutral angles, directions, and mechanical limits before completing setup.','muted');confirmation.setWordWrap(True);box.addWidget(confirmation);self.setup_confirm=QCheckBox('Assignments verified');box.addWidget(self.setup_confirm)
        self.assignment_choice.currentIndexChanged.connect(self.fill_assignment_fields);self.fill_assignment_fields();d.actions.addWidget(button('4 · Complete setup',self.complete_setup,'primary'));d.open();self.render_setup(getattr(self,'telemetry',{}).get('setup',{}))
    def fill_assignment_fields(self, _index=None):
        joint=self.assignment_choice.currentData()
        settings=self.config['joints'].get(joint,{})
        self.new_motor_id.setValue(LOGICAL_SERVO_IDS.get(joint,settings.get('id',11)))
        self.zero_deg.setValue(settings.get('zero_deg',120))
        self.direction.setCurrentIndex(self.direction.findData(settings.get('direction',1)))
        self.min_rad.setValue(settings.get('min_rad',-.5))
        self.max_rad.setValue(settings.get('max_rad',.5))
    def identify_motor(self):
        identity=self.motor_choice.currentData()
        if identity is None:self.message('Scan and select a motor first')
        else:self.send('setup_identify',{'id':identity,'delta_deg':3})
    def readdress_motor(self):
        identity=self.motor_choice.currentData()
        if identity is None:self.message('Scan and identify a motor first');return
        self.send('setup_readdress',{'id':identity,'new_id':self.new_motor_id.value()})
    def assign_motor(self):
        identity=self.motor_choice.currentData()
        if identity is None:self.message('Scan and select a motor first');return
        self.send('setup_assign',dict(joint=self.assignment_choice.currentData(),id=identity,zero_deg=self.zero_deg.value(),direction=self.direction.currentData(),min_rad=self.min_rad.value(),max_rad=self.max_rad.value()))
    def complete_setup(self):
        if self.setup_confirm.isChecked():self.send('setup_complete',{'confirmed':True})
        else:self.message('Verify and confirm the motor assignments first')
    def render_setup(self,setup):
        if not hasattr(self,'setup_panel') or self.setup_panel.closed:return
        current=self.motor_choice.currentData();result=setup.get('last_readdress') or {};new_id=result.get('new_id');signature=(result.get('old_id'),new_id,result.get('status'));
        if result and signature!=getattr(self,'_last_readdress_signature',None):
            self._last_readdress_signature=signature
            if result.get('status')=='verified':current=new_id
            self.readdress_status.setText('ID '+str(result.get('old_id'))+' → '+str(new_id)+' · '+str(result.get('status','unknown')))
        self.motor_choice.clear()
        for motor in setup.get('detected',[]):self.motor_choice.addItem(f"ID {motor['id']} · {motor.get('angle_deg',0):.1f}°",motor['id'])
        index=self.motor_choice.findData(current)
        if index>=0:self.motor_choice.setCurrentIndex(index)
        assignments=setup.get('assignments',{});self.assignment_status.setText(' · '.join(f'{joint_title(j)} = {v["id"]}' for j,v in assignments.items()))
        if assignments:self.config['joints']=assignments
    def on_connected(self,connected):
        was_connected=self.connected
        if connected and not self.connected and not self.config.get('_demo'):
            self.audio.speak('connected')
        self.connected=connected
        if not connected:
            self.cancel_b_hold()
            self.audio.silence()
            if was_connected and not self.config.get('_demo'):
                self.audio.speak('disconnected')
            self.rate_value.setText('—')
            self.telemetry={}
            self.calibration_pending=False
            self.calibration_result=''
            self.render_calibration({})
            self.finish_gait_switch()
        self.pump_source=None
        self.release_until=0.
        if not connected:
            self.render_tracking_mode({})
            self.tracking_warning.clear()
        self.connection.setText('Connected' if connected else 'Offline')
    def on_telemetry(self,telemetry):
        if self.connected and self.active:
            self.audio.update(telemetry,time.monotonic())
        rate=telemetry.get('gait_rate')
        self.rate_value.setText(f'{rate:.1%}' if rate is not None else '—')
        if telemetry.get('armed') is False:
            self.pump_source=None
            self.release_until=0.
        assignments=telemetry.get('setup',{}).get('assignments')
        if assignments:self.config['joints']=assignments
        self.render_calibration(telemetry)
        if self.config.get('model_id')==MODEL_ID and isinstance(telemetry.get('gaits'),list):
            available=set(telemetry['gaits'])
            if available!=self.available_gaits:
                self.available_gaits=available
                self.reload_gaits()
        self.telemetry=telemetry;self.demo_mode_button.setText('Switch demo to Drive' if telemetry.get('setup',{}).get('enabled') else 'Switch demo to motor setup');self.connection.setText(('DEMO · ' if self.config.get('_demo') else '')+('SETUP · ' if telemetry.get('setup',{}).get('enabled') else '')+('Armed' if telemetry.get('armed') else 'Disarmed')+' · '+self.ip.text());outputs=telemetry.get('outputs',{});self.output_label.setText('Pump '+('on' if outputs.get('pump') else 'off')+' · Valve '+('on' if outputs.get('valve') else 'off'));self.drive_status.setText('Gait '+str(telemetry.get('gait') or 'none')+' · '+('E-STOP LATCHED' if telemetry.get('estop') else 'L1 / hold button enables manual motion'))
        tracking=telemetry.get('tracking',{})
        self.render_tracking_mode(tracking)
        fault=tracking.get('fault')
        missing=tracking.get('missing',[])
        warning=''
        if telemetry.get('bus_ready') is False:
            warning='Waiting for BusLinker / servo power'
        elif fault:
            error=tracking['samples'][fault]['excess_deg']
            warning=f'Paused | {fault.upper()} {error:+.1f} deg | Check joint before Stand'
        elif tracking.get('warning'):
            warning='Tracking lag | '+tracking['warning'].upper()
        elif missing:
            warning='No feedback | '+missing[0].upper()
        elif tracking.get('degraded'):
            warning='Position checks delayed'
        elif tracking.get('factor',1.)<1.:
            joint=(tracking.get('limiting_joint') or 'recovering').upper()
            warning=f"{tracking.get('mode','adaptive').capitalize()} | {joint} | {tracking['factor']:.0%} of set speed"
        if telemetry.get('armed') and not warning:
            for name,(low,high) in telemetry.get('arm_limits_deg',{}).items():
                position=telemetry.get('positions',{}).get(name,0.)
                if not math.radians(low)<=position<=math.radians(high):
                    joint='Shoulder' if name=='arm_l' else 'Elbow'
                    warning=joint+' outside limits | Disarm and center arm'
                    break
        self.tracking_warning.setText(warning)
        script=telemetry.get('script',{})
        self.pause_cycle.setVisible(bool(telemetry.get('armed') and (script.get('active') in ('forward','backward') or script.get('remaining'))))
        active_gait=next((g for g in self.gaits if g['id']==telemetry.get('gait')),None)
        self.sync_gait_choice()
        imu=telemetry.get('imu',{})
        self.imu_button.setText('IMU '+str(imu.get('strength','?')).title()+('' if imu.get('state')=='ready' else ' !'))
        scale=telemetry.get('gait_speed_scale')
        turn_scale=telemetry.get('turn_speed_scale')
        if not self.motion_change_pending():
            self.turn_speed_choice.setEnabled(turn_scale is not None)
            for choice,value in ((self.speed_choice,scale),(self.turn_speed_choice,turn_scale)):
                if value is not None and not self.speed_dirty:
                    choice.blockSignals(True)
                    if choice.findData(value)<0:
                        choice.addItem(f'{value*100:g}%',value)
                    choice.setCurrentIndex(choice.findData(value))
                    choice.blockSignals(False)
            if turn_scale is None:
                self.turn_speed_choice.setText('Linked')
        if turn_scale is not None and scale is not None:
            changed=(scale!=self.speed_choice.currentData() or turn_scale!=self.turn_speed_choice.currentData())
            self.speed_label.setText(f'Active   Walk {scale:.0%}   Turn {turn_scale:.0%}')
            self.speed_label.setVisible(changed)
        else:
            self.speed_label.setText('Speed: '+(f'{scale*100:g}%' if isinstance(scale,(int,float)) else 'unknown'))
            if self.config.get('model_id')==MODEL_ID:
                self.speed_label.setVisible(scale!=self.speed_choice.currentData())
        pad_setup=(active_gait or {}).get('metadata',{}).get('pad_setup','')
        if isinstance(pad_setup,str) and pad_setup:self.drive_status.setText(self.drive_status.text()+'\n'+pad_setup)
        arm_note=(active_gait or {}).get('metadata',{}).get('arm_pose_note','')
        if isinstance(arm_note,str) and arm_note:self.drive_status.setText(self.drive_status.text()+'\n'+arm_note)
        if not telemetry.get('pivot_id') and (active_gait or {}).get('metadata',{}).get('allow_turning') is False:
            self.drive_status.setText(self.drive_status.text()+'\nTurning input ignored for this gait; forward/backward walking remains available.')
        ble=telemetry.get('ble',{});devices=ble.get('devices',[]);self.beacons=devices if isinstance(devices,list) else list(devices.values());self.ble_status.setText(str(ble.get('error') or ('BLE '+str(ble.get('mode','off')))));self.beacon_page=min(self.beacon_page,max(0,(len(self.beacons)-1)//6));self.render_beacons();self.render_setup(telemetry.get('setup',{}))
    def on_completed(self,kind,result):
        if kind in ('trot_stand','startup','shutdown','script') and self.active:
            self.audio.speak(kind)
        if kind in ('estop','disarm'):
            self.calibration_pending=False
            self.calibration_result=''
            self.render_calibration(getattr(self,'telemetry',{}))
        if kind=='grip':self.release_until=0.
        if kind == 'wifi_pi':
            self.ssh_busy = False
            self.pending_ssh_credentials = None
            try:
                self.save('wifi.json', {'ssid':result['ssid']})
            except OSError:
                self.message('Could not remember the hotspot name. Use Connect manually.')
            if result['queued']:
                text = 'Switch queued. Join the new Wi-Fi and try ' + result['hostname'] + '.local. If it fails, rejoin ' + result['ssid'] + '.'
                self.message(text)
            else:
                text = 'Hotspot  ' + result['ssid'] + '    Password  ' + result['key'] + '    Pi  ' + DIRECT_IP
            if self.ssh_panel:
                self.ssh_status.setText(text)
                self.ssh_fetch.setEnabled(True)
                for field in (self.ssh_host, self.ssh_user, self.ssh_port):
                    field.setEnabled(True)
            return
        if kind=='pi_update' and result.get('imu_setup'):
            self.ssh_busy=False
            self.updating=False
            self.application_update_button.setEnabled(True)
            self.pending_ssh_credentials=None
            if getattr(self,'ssh_panel',None):self.ssh_panel.accept()
            self.message('IMU configured. Keep level and still. Check live readings in Drive → IMU before enabling correction.')
            self.connect_robot()
            return
        if kind=='pi_update':
            self.ssh_busy=False
            try:
                self.remember_ssh_credentials()
                self.save('hardware-profile.json',{'host':self.normal_endpoint[0] if self.normal_endpoint else result['host'],'model_id':'me193-hardware-outward120-v2'})
            except OSError:
                self.on_failed('pi_update','Pi updated, but the Deck could not save its matching profile. Check local folder permissions and retry.');return
            if getattr(self,'ssh_panel',None):self.ssh_panel.accept()
            self.message('Pi updated. Reloading the matching controller profile...');self.restart_after_update();return
        if kind=='software_update':
            self.message('Application updated. Restarting...');self.restart_after_update();return
        if kind=='ssh_pair':
            self.ssh_busy=False
            if not getattr(self,'ssh_panel',None) or not self.ssh_panel.isVisible():return
            if result.get('host_key_required'):
                self.ssh_fingerprint=result['fingerprint']
                self.ssh_status.setText('First connection to '+result['host']+'. Confirm this is your Pi before trusting its SSH key:\n'+result['fingerprint'])
                self.ssh_trust.show();self.ssh_trust.setEnabled(True)
                return
            self.ip.setText(result['host']);self.token.setText(result['token']);self.ssh_password.clear()
            try:
                self.remember_ssh_credentials()
                if not self.direct_ssid and result['host'] != DIRECT_IP:save_pairing(self.config_dir,result['host'],self.port.value(),result['token'])
            except OSError:
                self.on_failed('ssh_pair','Token retrieved, but could not save it. Check local folder permissions.');return
            self.ssh_panel.accept()
            self.connect_robot();return
        if kind=='connect' and not self.direct_ssid and self.backend.host != DIRECT_IP and not self.config.get('_demo') and self.backend.token:
            try:save_pairing(self.config_dir,self.backend.host,self.backend.port,self.backend.token)
            except OSError:self.message('Connected, but could not save pairing. Check the state folder permissions.');return
        if kind in CALIBRATION_MESSAGES:
            self.calibration_pending=False
            self.calibration_result='' if kind=='servo_calibration_release' else CALIBRATION_MESSAGES[kind]
            if isinstance(result,dict) and 'telemetry' in result:self.on_telemetry(result['telemetry'])
            self.render_calibration(getattr(self,'telemetry',{}))
            self.message(CALIBRATION_MESSAGES[kind]);return
        if kind=='servo_calibration_capture':
            self.message('Measured straight position saved. No motor moved.');return
        if kind=='servo_center':
            self.message('Servo center saved on robot. No motor moved. Reload before editing again; Use Basic Stand before walking.')
            return
        if self.pending_speed is not None:
            if kind=='stop_motion' and self.gait_switch_stage=='speed-stopping':
                self.gait_switch_stage='speed-applying'
                payload={'scale':self.pending_speed}
                if self.pending_turn_speed is not None:
                    payload['turn_scale']=self.pending_turn_speed
                if not self.send('gait_speed',payload) and self.motion_change_pending():
                    self.on_failed('gait_speed','Could not apply speed. Release L1 and retry.')
                return
            if kind=='gait_speed' and self.gait_switch_stage=='speed-applying':
                telemetry=result.get('telemetry',{}) if isinstance(result,dict) else {}
                if (telemetry.get('gait_speed_scale')!=self.pending_speed or
                        (self.pending_turn_speed is not None and telemetry.get('turn_speed_scale')!=self.pending_turn_speed)):
                    self.on_failed('gait_speed','Robot did not confirm requested speed. Release L1 and retry.');return
                self.speed_dirty=False
                self.on_telemetry(telemetry);self.finish_gait_switch()
                self.message('Speed applied. Release L1, then hold it to move.');return
        if self.pending_gait:
            if kind=='gait_run' and self.gait_switch_stage=='running':
                state=result.get('telemetry',{})
                if (state.get('gait')!=self.pending_gait or state.get('pivot_id')!=self.pending_pivot
                        or state.get('right_pivot_id')!=self.pending_right_pivot):
                    self.on_failed(kind,'Pi did not confirm the chosen gait.');return
                self.on_telemetry(state);self.finish_gait_switch()
                self.audio.gait(self.gait_choice.text())
                count=state.get('script',{}).get('remaining',0)
                if state.get('pivot_id'):
                    self.message('Walk and pivot selected. Release L1 before driving.')
                    return
                if state.get('gait') in INVERTED_IDS:
                    self.message('Upside down only. Support robot, Arm, then Trot Stand.')
                    return
                self.message('Setting turn stance, then one turn.' if count>1 else 'One cycle started.' if count else 'Gait selected.')
                return
            if kind=='stop_motion' and self.gait_switch_stage=='stopping':
                self.gait_switch_stage='uploading'
                if not self.send('gait_upload',{'gait':self.pending_gait_definition}) and self.pending_gait:
                    self.on_failed('gait_upload','Could not upload gait. Release L1 and retry.')
                return
            if kind=='gait_upload' and self.gait_switch_stage=='uploading':
                self.gait_switch_stage='selecting'
                if not self.send('gait_select',{'id':self.pending_gait}) and self.pending_gait:
                    self.on_failed('gait_select','Could not select gait. Release L1 and retry.')
                return
            if kind=='gait_select' and self.gait_switch_stage=='selecting':
                telemetry=result.get('telemetry',{}) if isinstance(result,dict) else {}
                if telemetry.get('gait')!=self.pending_gait:
                    self.on_failed('gait_select','Robot did not confirm the requested gait. Release L1 and retry.');return
                self.on_telemetry(telemetry);self.finish_gait_switch()
                self.audio.gait(self.gait_choice.text())
                self.message('Gait selected. Release L1, then hold it to move.');return
        if kind in ('download_gaits','gait_update','updates'):self.reload_gaits()
        if kind not in ('heartbeat','manual','status','grip_pump'):self.message(kind.replace('_',' ')+' acknowledged')
    def on_failed(self,kind,error):
        # A heartbeat timeout need not change the SSID. Reuse the bounded
        # reconnect loop only for the remembered Pi on its direct address.
        if (kind == 'heartbeat' and self.direct_ssid and not self.connected
                and self.direct_ssid == self.load('wifi.json', {}).get('ssid')
                and self.ip.text().strip() == DIRECT_IP):
            self.wifi_retries = self.WIFI_ATTEMPTS
        if kind in CALIBRATION_MESSAGES:
            self.calibration_pending=False
            self.calibration_result=str(error)
            self.render_calibration(getattr(self,'telemetry',{}))
        if kind in ('ssh_pair','pi_update','wifi_pi'):self.pending_ssh_credentials=None
        if kind in ('software_update','pi_update'):self.updating=False;self.application_update_button.setEnabled(True)
        if kind in ('pi_update','wifi_pi'):
            self.ssh_busy=False
            if getattr(self,'ssh_panel',None):
                self.ssh_status.setText(str(error));self.ssh_fetch.setEnabled(True)
                self.ssh_host.setEnabled(True);self.ssh_user.setEnabled(True);self.ssh_port.setEnabled(True)
        if kind=='ssh_pair':self.ssh_busy=False
        if kind=='ssh_pair' and getattr(self,'ssh_panel',None):
            self.ssh_password.clear();self.ssh_status.setText(str(error));self.ssh_fetch.setEnabled(True);self.ssh_trust.hide()
            self.ssh_host.setEnabled(True);self.ssh_user.setEnabled(True);self.ssh_port.setEnabled(True)
        if kind in ('gait_run','gait_upload','gait_select','gait_speed','stop_motion') and self.motion_change_pending():self.finish_gait_switch()
        self.message(str(error))
        if kind!='heartbeat' and self.active and self.b_since is None:
            self.audio.error(error,time.monotonic())
        if kind=='manual':self.reset_input()
    def start_pump(self,source):
        if not self.connected or not self.active or self.updating or self.page or self.overlays:return
        if getattr(self,'telemetry',{}).get('armed') is False:
            self.message('Arm before pumping.')
            return
        self.release_until=0.
        self.pump_source=source
        self.refresh_pump()
    def refresh_pump(self):
        self.send('grip_pump')
        self.next_pump_refresh=time.monotonic()+.15
    def pause_pump(self,source):
        if self.pump_source==source:
            self.pump_source=None
            self.send('grip_hold')
    def release_grip(self):
        self.pump_source=None
        self.release_until=time.monotonic()+1.
        self.send('grip',{'closed':False})
    def send_heartbeat(self):
        if self.connected and self.active and not self.preview:self.backend.command('heartbeat',{})
    def tick(self):
        if self.preview:return
        self.audio.expire(time.monotonic())
        axes=(0.,0.,0.,0.);pressed=set();present=False
        if self.gamepad:
            try:axes,pressed,present=self.gamepad.poll()
            except Exception as exc:self.gamepad=None;self.message('Gamepad disconnected · '+str(exc))
        edges=pressed-self.previous;self.previous=pressed
        if present and 'b' in pressed and self.active:
            now=time.monotonic()
            if self.b_since is None:
                self.b_since=now
                self.stop_motion()
                if self.pump_source:self.pause_pump(self.pump_source)
                self.audio.speak('hold')
            remaining=1.-(now-self.b_since)
            if remaining<=0 and not self.b_fired:
                self.b_fired=True
                self.stop()
            self.stop_button.setText('E-stop' if self.b_fired else f'E-stop {remaining:.1f}s')
            return
        self.cancel_b_hold()
        if 'rb' in edges and self.active and self.connected and not self.updating:
            self.audio.report_heading(time.monotonic())
        if self.motion_change_pending() and time.monotonic()>self.gait_switch_deadline:
            self.on_failed('gait_select','Motion setting change timed out. Release L1 and retry.')
        if not 'lb' in pressed and not self.motion_change_pending():self.inhibit=False
        enabled=self.held or ('lb' in pressed and not self.inhibit)
        driving=not self.motion_change_pending() and not self.updating and self.connected and self.active and self.page==0 and not self.overlays and enabled
        if self.active:
            if 'a' in edges:
                if isinstance(QApplication.focusWidget(),QPushButton):QApplication.focusWidget().click()
            if 'down' in edges or 'right' in edges:self.focusNextChild()
            if 'up' in edges or 'left' in edges:self.focusPreviousChild()
        driving=driving and not self.motion_change_pending() and not self.overlays and self.page==0 and (self.held or ('lb' in pressed and not self.inhibit))
        sticks=tuple(v if abs(v)>.16 else 0. for v in axes)
        physical=present and 'lb' in pressed
        if self.active and not self.page and not self.overlays:
            self.show_drive(sticks if physical or (present and not self.held and not self.move_pad.held) else self.touch_move+self.touch_arm)
        if driving and time.monotonic()-self.last_drive>=.1:
            self.last_drive=time.monotonic()
            x,y,rx,ry=sticks if physical else self.touch_move+self.touch_arm
            self.send('manual',dict(forward=-y,turn=x,arm_x=rx,arm_y=-ry))
        if self.was_driving and not driving:self.stop_motion()
        self.was_driving=driving
        if not self.active or self.page or self.overlays or self.updating or not self.connected:
            if self.pump_source:self.pause_pump(self.pump_source)
            return
        if 'y' in edges:self.release_grip()
        elif 'x' in edges and 'y' not in pressed:self.start_pump('pad')
        elif self.pump_source=='pad' and 'x' not in pressed:self.pause_pump('pad')
        elif self.pump_source and time.monotonic()>=self.next_pump_refresh:self.refresh_pump()
        elif self.release_until>time.monotonic():
            # A simultaneous neutral-stick command can cancel queued work.
            self.send('grip',{'closed':False})
    def cancel_b_hold(self):
        if self.b_since is not None:
            self.reset_input()
            self.b_since=None
            self.b_fired=False
            self.stop_button.setText('E-stop | B 1s')

    def app_state(self,state):
        self.active=state==Qt.ApplicationActive
        if not self.active:
            self.cancel_b_hold()
            self.audio.silence()
            for control in self.findChildren(TouchButton):
                control.cancel_touch()
            self.stop_motion()
        if not self.active and self.pump_source:self.pause_pump(self.pump_source)
    def keyPressEvent(self,event):
        if event.key()==Qt.Key_Space and not isinstance(QApplication.focusWidget(),QLineEdit):self.stop();event.accept()
        elif event.key()==Qt.Key_Escape and self.overlays:self.overlays[-1].reject();event.accept()
        else:super().keyPressEvent(event)
    def resizeEvent(self,event):
        super().resizeEvent(event)
        for panel in self.overlays:panel.setGeometry(self.rect())
    def closeEvent(self,event):
        if self.updating:self.message('Finishing the update. The app will restart automatically.');event.ignore();return
        self.audio.silence()
        self.timer.stop();self.heartbeat.stop();self.update_timer.stop();self.backend.shutdown();event.accept()
