"""Dockable RG2-FT panel following the ROS/RViz panel's command/readout layout."""
import math

import carb.eventdispatcher
import omni.ext
import omni.kit.actions.core
import omni.kit.app
import omni.ui as ui
import omni.usd
from isaacsim.gui.components.menu import MenuItemDescription
from omni.kit.menu.utils import add_menu_items, remove_menu_items

from .runtime import Controller
from isaacsim.core.simulation_manager import SimulationManager as SM

TITLE = 'RG2-FT Controller'
CURRENT = None


class Extension(omni.ext.IExt):
    def on_startup(self, ext_id):
        global CURRENT
        CURRENT = self
        self._name = omni.ext.get_extension_name(ext_id)
        self.controller = None
        self.notice = None
        self._elapsed = 0.
        self.readouts = {}
        self.buttons = {}
        self.window = ui.Window(TITLE, width=480, height=900, visible=False,
                                dockPreference=ui.DockPreference.LEFT_BOTTOM)
        with self.window.frame:
            self._build()
        self._registry = omni.kit.actions.core.get_action_registry()
        self._registry.register_action(self._name, 'show', self.show)
        self._menu = [MenuItemDescription(name='Robotics', sub_menu=[
            MenuItemDescription(name=TITLE, onclick_action=(self._name, 'show'))])]
        add_menu_items(self._menu, 'Tools')
        self._update = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            self._on_update, name='RG2-FT panel cached status')
        self._closing = carb.eventdispatcher.get_eventdispatcher().observe_event(
            event_name=omni.usd.get_context().stage_event_name(omni.usd.StageEventType.CLOSING),
            on_event=self._stage_closing, observer_name='RG2-FT panel stage close')

    def show(self):
        self.window.visible = True
        self.window.focus()

    def _build(self):
        with ui.ScrollingFrame():
            with ui.VStack(spacing=4, height=0):
                ui.Label('RG2-FT control', height=25, style={'font_size': 20})
                with ui.HStack(height=28, spacing=6):
                    ui.Label('Gripper prim', width=90)
                    self.root_model = ui.StringField(identifier='rg2ftPrim').model
                    self.root_model.set_value('/World/rg2_ft')
                    self.buttons['apply'] = ui.Button('Apply', width=65, clicked_fn=self._apply,
                                                       identifier='rg2ftApply')
                ui.Label('Enter the gripper path. Click Apply, then Play. Use the mover only for a standalone gripper.', height=32, word_wrap=True)
                with ui.CollapsableFrame('Command', collapsed=False):
                    with ui.VStack(spacing=6, height=0):
                        self.width_model = self._number('CAD width', 'm', .050, 0., .100, .001, 'rg2ftWidth')
                        self.force_model = self._number('Force target', 'N', 5., .05, 40., 1., 'rg2ftForce')
                        ui.Label('Configured width: 0.0000 - 0.1000 m', height=20)
                        ui.Label('Width is normalized to the CAD joint endpoints;\nit is not the gap between the pads.', height=30, word_wrap=True)
                with ui.HStack(height=30, spacing=5):
                    for name, caption in [('open', 'Open'), ('close', 'Close'), ('target', 'Send target')]:
                        self.buttons[name] = ui.Button(caption, clicked_fn=lambda n=name: self._send(n),
                                                       identifier='rg2ft' + name.title())
                self.buttons['stop'] = ui.Button('Stop', height=30, clicked_fn=self._stop, identifier='rg2ftStop',
                                                tooltip='Stop the finger command and hold the current opening. The timeline keeps running.')
                with ui.CollapsableFrame('Live state', collapsed=False):
                    with ui.VStack(spacing=3, height=0):
                        for key, caption in [('width', 'CAD width (m)'), ('moving', 'Moving'),
                                             ('grip', 'Grip detected'), ('backend', 'Backend')]:
                            with ui.HStack(height=20):
                                ui.Label(caption, width=220)
                                self.readouts[key] = ui.Label('--', alignment=ui.Alignment.RIGHT_CENTER)
                        self.connection = ui.Label('Not connected', height=20, word_wrap=True)
                        self.outcome = ui.Label('Open your scene and Apply.', height=75, word_wrap=True)
                with ui.CollapsableFrame('Fingertip sensors', collapsed=False):
                    with ui.VStack(spacing=3, height=0):
                        with ui.HStack(height=20):
                            ui.Label('', width=125)
                            ui.Label('Left', alignment=ui.Alignment.RIGHT_CENTER)
                            ui.Label('Right', alignment=ui.Alignment.RIGHT_CENTER)
                            ui.Label('', width=42)
                        for key, caption, unit in [('fx', 'Force X', 'N'), ('fy', 'Force Y', 'N'),
                                                  ('fz', 'Force Z', 'N'), ('tx', 'Torque X', 'N·m'),
                                                  ('ty', 'Torque Y', 'N·m'), ('tz', 'Torque Z', 'N·m'),
                                                  ('normal', 'Normal force', 'N'), ('proximity', 'Proximity', 'm'),
                                                  ('ft_health', 'Force / torque', ''), ('prox_health', 'Proximity', '')]:
                            with ui.HStack(height=20, spacing=4):
                                ui.Label(caption, width=125)
                                for side in ('left', 'right'):
                                    self.readouts[side + '_' + key] = ui.Label('--', alignment=ui.Alignment.RIGHT_CENTER)
                                ui.Label(unit, width=42)
                        self.sensor_caption = ui.Label('', height=40, word_wrap=True)
                ui.Label('Force target controls the mean of both pad normal forces.\nControl: 120 Hz · Physics: 600 Hz · Sensors: 150 Hz.\nPosition moves use the measured RG2-FT motion profile.', height=50, word_wrap=True)
                ui.Button('Disconnect', clicked_fn=self._disconnect, height=28, identifier='rg2ftDisconnect',
                          tooltip='Pause simulation, release this controller and restore its temporary settings.')

    @staticmethod
    def _number(caption, unit, value, low, high, step, identifier):
        with ui.HStack(height=27, spacing=6):
            ui.Label(caption, width=125)
            field = ui.FloatDrag(min=low, max=high, step=step, identifier=identifier,
                                 format='%.4f' if unit == 'm' else '%.1f')
            field.model.set_value(value)
            def clamp(model):
                number = model.get_value_as_float()
                bounded = min(high, max(low, number)) if math.isfinite(number) else low
                if number != bounded:
                    model.set_value(bounded)
            field.model.add_value_changed_fn(clamp)
            ui.Label(unit, width=42)
        return field.model

    def _apply(self):
        self.notice = None
        candidate = None
        try:
            if self.controller:
                self.controller.disconnect()
                self.controller = None
            candidate = Controller(self.root_model.get_value_as_string().strip())
            self.controller = candidate.connect()
            self._refresh()
        except Exception as error:
            if candidate:
                candidate.disconnect()
            self.notice = str(error)
            self.outcome.text = self.notice

    def _send(self, kind):
        self.notice = None
        try:
            if self.controller is None:
                raise RuntimeError('Apply the gripper path, then press Play first.')
            if self.root_model.get_value_as_string().strip() != self.controller.root:
                raise RuntimeError('Apply the edited gripper path before sending a command.')
            target = {'open': .100, 'close': 0.}.get(kind, self.width_model.get_value_as_float())
            self.controller.command(target, self.force_model.get_value_as_float())
            self.outcome.text = 'Command queued'
        except Exception as error:
            self.notice = str(error)
            self.outcome.text = self.notice

    def _stop(self):
        self.notice = None
        if self.controller:
            self.controller.stop()
            self.outcome.text = 'Stop requested'

    def _disconnect(self):
        self.notice = None
        if self.controller:
            self.controller.disconnect()
            self.controller = None
        self._refresh()

    def _stage_closing(self, _event):
        self.notice = None
        if self.controller:
            self.controller.disconnect(closing_stage=True)
            self.controller = None
        self._refresh()

    def _on_update(self, event):
        self._elapsed += float((event.payload or {}).get('dt', 0.))
        if self.window.visible and self._elapsed >= .1:
            self._elapsed = 0.
            self._refresh()

    def _refresh(self):
        state = self.controller.snapshot() if self.controller else {}
        live = state.get('live', False)
        for label in self.readouts.values():
            label.text = '--'
        if state:
            self.readouts['backend'].text = 'Newton / MuJoCo CPU' if state['engine'] == 'newton' else 'PhysX CPU'
            self.connection.text = 'Connected · ' + ('Live' if live else 'Paused' if state.get('paused') else 'Waiting for physics')
            self.outcome.text = self.notice or state['message']
        else:
            engine = SM.get_active_physics_engine()
            self.readouts['backend'].text = {'physx': 'PhysX (active)', 'newton': 'Newton (active)'}.get(engine, str(engine))
            self.connection.text = 'Not connected'
            self.outcome.text = self.notice or 'Match the viewport physics engine to the asset, then Apply and Play.'
        sample = state.get('sample') if live else None
        self.sensor_caption.text = 'Left and right refer to the finger markings and sensor axes.'
        if live:
            self.readouts['width'].text = f'{state["width_m"]:.4f}'
            self.readouts['moving'].text = 'Yes' if state['moving'] else 'No'
            self.readouts['grip'].text = 'Yes' if state['grip'] else 'No'
        for side in ('left', 'right'):
            health = 'Paused' if state.get('paused') else 'Waiting' if state.get('connected') else 'Disconnected'
            for key in ('ft_health', 'prox_health'):
                self.readouts[side + '_' + key].text = health
            if not sample:
                continue
            data = sample.get('measurement_sensors', {}).get(side)
            if data is None:
                for key in ('ft_health', 'prox_health'):
                    self.readouts[side + '_' + key].text = 'Missing sensor frame'
                continue
            for key, value in zip(('fx', 'fy', 'fz', 'tx', 'ty', 'tz'), data['force_n'] + data['torque_nm']):
                self.readouts[side + '_' + key].text = f'{value:.4f}' if key.startswith('t') else f'{value:.2f}'
            self.readouts[side + '_normal'].text = f'{data["normal_force_n"]:.2f}'
            self.readouts[side + '_ft_health'].text = 'Overload' if any(data['nominal_capacity_exceeded']) else 'Live'
            proximity = data['proximity']
            self.readouts[side + '_proximity'].text = f'{proximity["distance_m"]:.4f}' if proximity['valid'] else 'No return'
            self.readouts[side + '_proximity'].tooltip = str(proximity.get('hit') or 'No collider within 100 mm')
            self.readouts[side + '_prox_health'].text = 'Live'

    def on_shutdown(self):
        global CURRENT
        self._update = self._closing = None
        self._disconnect()
        remove_menu_items(self._menu, 'Tools')
        self._registry.deregister_action(self._name, 'show')
        self.window.destroy()
        CURRENT = None
