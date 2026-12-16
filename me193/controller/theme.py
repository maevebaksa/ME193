"""ME134 native visual components, adapted for ME193. Source: maevebaksa/ME134-Code tools/deck_native.py."""

from PySide6.QtCore import Qt, Signal, QPointF, QEvent

from PySide6.QtGui import QColor, QPainter, QPen, QMouseEvent, QEventPoint

from PySide6.QtWidgets import QApplication, QWidget, QVBoxLayout, QHBoxLayout, QLabel, QPushButton, QSlider, QSpinBox, QDoubleSpinBox, QFrame, QScrollArea

STYLE = '''
* {font-family: "Segoe UI", "Noto Sans", sans-serif; font-size: 18px; color: #e0e3e8;}
QWidget {background: #0f1418;}
QFrame#card {background: #192127; border-radius: 28px;}
QFrame#card QLabel, QFrame#card QCheckBox, QFrame#card QWidget#transparent {background: transparent;}
QScrollArea#panelScroll, QWidget#panelViewport, QWidget#panelBody {background: #192127; border: none;}
QLabel#title {font-size: 32px; font-weight: 650;}
QLabel#heading {font-size: 24px; font-weight: 600;}
QLabel#muted {color: #a6b4c0; font-size: 16px;}
QLabel#notice {color: #98cbff; font-size: 16px;}
QPushButton {background: #263640; border: 2px solid transparent; border-radius: 22px; padding: 10px 20px; min-height: 30px;}
QPushButton:hover {background: #344c5b;}
QPushButton:checked, QPushButton#primary {background: #98cbff; color: #003354;}
QPushButton:focus, QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus {border: 2px solid #e0f1ff;}
QPushButton:pressed {background: #cde5ff; color: #001d32;}
QPushButton#stop {background: #ffb4ab; color: #690005; font-weight: 700;}
QPushButton:disabled {color: #687783; background: #222a30;}
QLineEdit, QSpinBox, QDoubleSpinBox {background: #26323b; border: 2px solid transparent; border-radius: 14px; padding: 10px; min-height: 28px;}
QSlider {min-height: 38px; background: #192127;}
QSlider::groove:horizontal {height: 8px; background: #3e4d59; border-radius: 4px;}
QSlider::sub-page:horizontal {background: #98cbff; border-radius: 4px;}
QSlider::handle:horizontal {width: 24px; margin: -9px 0; background: #98cbff; border-radius: 12px;}
QSlider:focus::handle:horizontal {background: #ffffff;}
QCheckBox {spacing: 14px; padding: 10px; background: transparent;}
QCheckBox::indicator {width: 26px; height: 26px; border: 2px solid #a6b4c0; border-radius: 8px; background: #263640;}
QCheckBox::indicator:checked {background: #98cbff; border-color: #98cbff;}
QCheckBox::indicator:focus {border-color: #ffffff;}
QProgressBar {background: #34434e; border: 0; border-radius: 4px; max-height: 8px;}
QProgressBar::chunk {background: #98cbff; border-radius: 4px;}
QFrame#overlay {background: rgba(0, 0, 0, 170);}
'''

def label(text, role=None):
    widget = QLabel(text)
    if role: widget.setObjectName(role)
    return widget

class TouchButton(QPushButton):
    def __init__(self,*args):
        super().__init__(*args); self.setAttribute(Qt.WA_AcceptTouchEvents); self.touch_id=None

    def cancel_touch(self):
        if self.touch_id is not None:
            self.touch_id=None
            held=self.isDown()
            self.setDown(False)
            if held:self.released.emit()

    def event(self,event):
        kind=event.type()
        if kind in (QEvent.Hide,QEvent.EnabledChange,QEvent.WindowDeactivate,QEvent.TouchCancel):
            self.cancel_touch()
        if kind==QEvent.TouchCancel:
            event.accept()
            return True
        if kind not in (QEvent.TouchBegin,QEvent.TouchUpdate,QEvent.TouchEnd):
            return super().event(event)
        event.accept()
        points=event.points()
        point=next((p for p in points if p.id()==self.touch_id),None)
        if point is None and kind==QEvent.TouchBegin:
            self.cancel_touch()
        if self.touch_id is None:
            point=next((p for p in points if p.state()==QEventPoint.State.Pressed),None)
            if point is None or not self.isEnabled():return True
            self.touch_id=point.id()
            pos=point.position()
            # Call the button handler directly. Re-dispatching mouse presses
            # through QApplication can leave global mouse routing out of sync.
            self.mousePressEvent(QMouseEvent(QEvent.MouseButtonPress,pos,point.globalPosition(),
                                             Qt.LeftButton,Qt.LeftButton,Qt.NoModifier))
            return True
        if point is None:
            if kind==QEvent.TouchEnd:self.cancel_touch()
            return True
        ending=kind==QEvent.TouchEnd or point.state()==QEventPoint.State.Released
        pos=point.position()
        if ending:self.touch_id=None
        self.mouseMoveEvent(QMouseEvent(QEvent.MouseMove,pos,point.globalPosition(),
                                        Qt.NoButton,Qt.LeftButton,Qt.NoModifier))
        if ending:
            self.mouseReleaseEvent(QMouseEvent(QEvent.MouseButtonRelease,pos,point.globalPosition(),
                                               Qt.LeftButton,Qt.NoButton,Qt.NoModifier))
        return True

def button(text, callback=None, role=None):
    widget = TouchButton(text)
    widget.setFocusPolicy(Qt.StrongFocus)
    if role: widget.setObjectName(role)
    if callback: widget.clicked.connect(lambda _=False: callback())
    return widget

def row(*widgets):
    box = QHBoxLayout(); box.setSpacing(12)
    for widget in widgets: box.addWidget(widget)
    return box

def card():
    widget = QFrame(); widget.setObjectName('card')
    layout = QVBoxLayout(widget); layout.setContentsMargins(24, 22, 24, 22); layout.setSpacing(16)
    return widget, layout

def number(value, low, high, decimals=0):
    widget = QDoubleSpinBox() if decimals else QSpinBox()
    widget.setRange(low, high)
    if decimals: widget.setDecimals(decimals); widget.setSingleStep(.1)
    widget.setValue(value)
    return widget

class InlinePanel(QFrame):
    finished = Signal(int)

    def __init__(self, owner, title):
        super().__init__(owner)
        self.owner = owner; self.setObjectName('overlay'); self.hide()
        self.panel, shell = card()
        self.panel.setMinimumWidth(560); self.panel.setMaximumWidth(820)
        self.container = QVBoxLayout(self); self.container.setContentsMargins(40,24,40,24)
        self.container.addStretch()
        middle = QHBoxLayout(); middle.addStretch(); middle.addWidget(self.panel); middle.addStretch()
        self.container.addLayout(middle); self.container.addStretch()
        shell.addLayout(row(label(title,'heading'),button('Close',self.reject)))
        self.scroll=QScrollArea(); self.scroll.setWidgetResizable(True); self.scroll.setFrameShape(QFrame.NoFrame)
        self.scroll.setObjectName('panelScroll'); self.scroll.viewport().setObjectName('panelViewport')
        self.scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        body=QWidget(); body.setObjectName('panelBody')
        self.content=QVBoxLayout(body); self.content.setContentsMargins(0,0,0,0); self.content.setSpacing(12)
        self.scroll.setWidget(body); shell.addWidget(self.scroll)
        self.actions=QHBoxLayout(); shell.addLayout(self.actions)
        self.result = 0; self.previous = None; self.closed = False

    def fit_below_navigation(self):
        if not hasattr(self,'scroll'): return
        top=max(control.mapTo(self.owner,control.rect().bottomLeft()).y()
                for control in self.owner.nav+[self.owner.stop_button])+12
        available=max(100,self.owner.height()-top-16)
        self.container.setContentsMargins(24,top,24,16)
        # Keep the title/Close outside the scroll area. Tall content gets a
        # bounded viewport instead of extending behind the raised navigation.
        self.panel.setMaximumHeight(available)
        footer=self.actions.sizeHint().height() if self.actions.count() else 0
        self.scroll.setFixedHeight(max(40,min(self.content.sizeHint().height(),available-116-footer)))

    def resizeEvent(self,event):
        super().resizeEvent(event); self.fit_below_navigation()

    def open(self):
        self.previous = QApplication.focusWidget()
        self.owner.stop_motion()
        self.owner.reset_input()
        self.owner.overlays.append(self)
        self.setGeometry(self.owner.rect()); self.show(); self.raise_()
        self.fit_below_navigation()
        for control in self.owner.nav+[self.owner.stop_button]: control.raise_()
        controls = self.panel.findChildren(QPushButton)
        if controls: controls[0].setFocus()

    def finish(self, result):
        if self not in self.owner.overlays: return
        self.result = result; self.closed = True; self.hide(); self.owner.overlays.remove(self)
        self.owner.reset_input(); self.finished.emit(result)
        if self.previous and self.previous.isVisible(): self.previous.setFocus()
        self.deleteLater()

    def accept(self): self.finish(1)
    def reject(self): self.finish(0)

    def keyPressEvent(self,event):
        if event.key() == Qt.Key_Escape: self.reject(); event.accept()
        else: super().keyPressEvent(event)

class InlineChoice(TouchButton):
    currentIndexChanged = Signal(int)

    def __init__(self, owner):
        super().__init__(owner)
        self.owner = owner; self.items = []; self.index = -1
        self.clicked.connect(self.showPopup)

    def clear(self): self.items.clear(); self.index = -1; self.setText('Choose')
    def addItem(self, text, data):
        self.items.append((text,data))
        if self.index < 0: self.setCurrentIndex(0)
    def currentData(self): return self.items[self.index][1] if self.index >= 0 else None
    def findData(self,data): return next((i for i,item in enumerate(self.items) if item[1]==data),-1)
    def setCurrentIndex(self,index):
        if 0 <= index < len(self.items):
            self.index = index; self.setText(self.items[index][0]+'  >'); self.currentIndexChanged.emit(index)
    def showPopup(self):
        title='Choose'
        if self is getattr(self.owner,'gait_choice',None) and self.owner.config.get('model_id')=='me193-hardware-outward120-v2':
            title='Run one cycle' if getattr(self.owner,'telemetry',{}).get('armed') else 'Select gait'
        d,box = self.owner.dialog(title)
        page = max(0,self.index)//6
        items = self.items.copy()
        choices = []
        for n in range(min(6,len(items))):
            def choose(n=n):
                i = page*6+n
                # A telemetry refresh must never run a different gait by index.
                if items != self.items or i >= len(items):
                    d.reject()
                    return
                self.setCurrentIndex(i)
                d.accept()
            b = button(items[n][0],choose)
            # Reserve every slot even when opening on a partial last page.
            policy = b.sizePolicy()
            policy.setRetainSizeWhenHidden(True)
            b.setSizePolicy(policy)
            box.addWidget(b)
            choices.append(b)
        def render():
            for n,b in enumerate(choices):
                i=page*6+n
                if i<len(items): b.setText(items[i][0])
                b.setVisible(i<len(items))
            if len(items)>6:
                previous.setEnabled(page>0)
                following.setEnabled((page+1)*6<len(items))
            d.scroll.verticalScrollBar().setValue(0)
        def turn(delta):
            nonlocal page
            page=max(0,min(page+delta,(len(items)-1)//6))
            render()
            d.fit_below_navigation()
        if len(items)>6:
            previous=button('<',lambda:turn(-1))
            following=button('>',lambda:turn(1))
            d.actions.addWidget(previous)
            d.actions.addWidget(following)
        render()
        d.open()


class MaterialSlider(QSlider):
    def paintEvent(self, _):
        p = QPainter(self); p.setRenderHint(QPainter.Antialiasing)
        left, right, y = 14, self.width()-14, self.height()/2
        x = left+(right-left)*(self.value()-self.minimum())/max(1,self.maximum()-self.minimum())
        p.setPen(QPen(QColor('#3e4d59'),8,Qt.SolidLine,Qt.RoundCap)); p.drawLine(QPointF(left,y),QPointF(right,y))
        p.setPen(QPen(QColor('#98cbff'),8,Qt.SolidLine,Qt.RoundCap)); p.drawLine(QPointF(left,y),QPointF(x,y))
        p.setPen(QPen(QColor('#ffffff'),2) if self.hasFocus() else Qt.NoPen)
        p.setBrush(QColor('#98cbff')); p.drawEllipse(QPointF(x,y),12,12)

    def mousePressEvent(self,event):
        if event.button() == Qt.LeftButton:
            self.setFocus(); self.setSliderDown(True); self.mouseMoveEvent(event)

    def mouseMoveEvent(self,event):
        if self.isSliderDown():
            fraction = max(0,min(1,(event.position().x()-14)/max(1,self.width()-28)))
            self.setValue(round(self.minimum()+fraction*(self.maximum()-self.minimum())))

    def mouseReleaseEvent(self,event):
        self.setSliderDown(False)

class Pad(QWidget):
    changed = Signal(float, float, bool)

    def __init__(self):
        super().__init__()
        self.x = self.y = 0
        self.live_axes = (0.,0.,0.,0.)
        self.held = False
        self.touch_id = None
        self.setMinimumSize(220, 220)
        self.setAttribute(Qt.WA_AcceptTouchEvents)
        self.setObjectName('transparent')

    def event(self, event):
        kind=event.type()
        if kind in (QEvent.Hide,QEvent.WindowDeactivate,QEvent.TouchCancel,QEvent.EnabledChange):
            if self.held:self.mouseReleaseEvent(event)
        if kind==QEvent.TouchCancel:
            event.accept()
            return True
        if kind in (QEvent.TouchBegin,QEvent.TouchUpdate,QEvent.TouchEnd):
            event.accept()
            point=next((p for p in event.points() if p.id()==self.touch_id),None)
            if kind==QEvent.TouchBegin and point is None and self.held:
                self.mouseReleaseEvent(event)
            if self.touch_id is None:
                point=next((p for p in event.points() if p.state()==QEventPoint.State.Pressed),None)
                if point is None:return True
                self.touch_id=point.id()
                self.held=True
            if kind==QEvent.TouchEnd or (point and point.state()==QEventPoint.State.Released):
                self.mouseReleaseEvent(event)
            elif point is not None:
                self.move(point)
            return True
        return super().event(event)

    def paintEvent(self, _):
        p = QPainter(self); p.setRenderHint(QPainter.Antialiasing)
        center = QPointF(self.width()/2, self.height()/2)
        p.fillRect(self.rect(),QColor('#192127'))
        radius = min(self.width(), self.height())*.40
        p.setPen(QPen(QColor('#3c5263'), 2)); p.setBrush(QColor('#1e2e39'))
        p.drawEllipse(center, radius, radius)
        p.drawLine(center+QPointF(-radius*.75, 0), center+QPointF(radius*.75, 0))
        p.drawLine(center+QPointF(0, -radius*.75), center+QPointF(0, radius*.75))
        p.setBrush(Qt.NoBrush)
        p.setPen(QPen(QColor('#3c5263'),1,Qt.DashLine))
        p.drawEllipse(center, radius*.5, radius*.5)
        x,y,rx,ry = self.live_axes
        tip = center+QPointF(x*radius,y*radius)
        p.setPen(QPen(QColor('#98cbff'),4))
        p.drawLine(center,tip)
        p.setPen(Qt.NoPen); p.setBrush(QColor('#98cbff'))
        p.drawEllipse(tip,17,17)
        if rx or ry:
            p.setBrush(Qt.NoBrush); p.setPen(QPen(QColor('#ffcb82'),4))
            p.drawEllipse(center+QPointF(rx*radius,ry*radius),22,22)

    def show_axes(self, axes):
        # Display only. Never generate touch input from the physical sticks.
        if self.live_axes != axes:
            self.live_axes = axes
            self.update()

    def move(self, event):
        radius = min(self.width(), self.height())*.4
        self.x = max(-1, min(1, (event.position().x()-self.width()/2)/radius))
        self.y = max(-1, min(1, (event.position().y()-self.height()/2)/radius))
        self.changed.emit(self.x, self.y, True); self.update()

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton: self.held = True; self.move(event)

    def mouseMoveEvent(self, event):
        if self.held: self.move(event)

    def mouseReleaseEvent(self, _):
        self.touch_id = None
        self.held = False; self.x = self.y = 0
        self.changed.emit(0, 0, False); self.update()
