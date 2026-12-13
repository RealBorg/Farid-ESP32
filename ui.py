"""Single-button action menu and persistent OLED notifications."""
from button import SHORT, LONG

ACTIONS = ('SEND BEACON', 'SAVE TRACKING', 'POWER OFF', 'BACK')
CONFIRM = ('YES', 'NO', 'CANCEL')


class UI:
    def __init__(self):
        self.mode = 'screen'
        self.actions = ACTIONS
        self.index = 0
        self.title = ''
        self.text = ''

    def gesture(self, event):
        if event not in (SHORT, LONG):
            return None
        if self.mode == 'screen':
            if event == SHORT:
                return 'next'
            self.index = 0
            self.mode = 'menu'
        elif self.mode == 'menu':
            if event == SHORT:
                self.index = (self.index+1) % len(self.actions)
            else:
                action = self.actions[self.index]
                if action == 'BACK':
                    self.mode = 'screen'
                else:
                    return action
        elif self.mode == 'confirm':
            if event == SHORT:
                self.index = (self.index+1) % len(CONFIRM)
            else:
                choice=CONFIRM[self.index]
                if choice == 'CANCEL': self.mode='screen'
                else: return 'SAVE AND POWER OFF' if choice=='YES' else 'POWER OFF WITHOUT SAVE'
        elif self.mode == 'notice' and event == LONG:
            self.mode = 'screen'
        # No dismissal during pending TX. Short press on [OK] is inert.
        return None

    def confirm_power_off(self):
        self.mode='confirm'
        self.index=0

    def choices(self):
        return CONFIRM if self.mode=='confirm' else self.actions

    def notify(self, title, text='', pending=False):
        self.mode = 'pending' if pending else 'notice'
        self.title = title
        self.text = text

    def render_key(self):
        if self.mode in ('menu','confirm'):
            return (self.mode, self.index)
        if self.mode in ('notice', 'pending'):
            return (self.mode, self.title, self.text)
        return None
