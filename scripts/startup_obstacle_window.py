"""Two-second departure window requested by the operator; scans keep running."""
import threading
import time
import dynamic_reconfigure.client
import rospy
from std_srvs.srv import Empty


class StartupObstacleWindow:
    SECONDS = 2.0
    LAYERS = ('/move_base/global_costmap/obstacles_layer',
              '/move_base/local_costmap/obstacles_layer')

    def __init__(self, notify=lambda **values: None):
        self.notify = notify
        self.lock = threading.RLock()
        self.saved = []
        self.timer = None

    def start(self):
        clients = [(dynamic_reconfigure.client.Client(name, timeout=2), name)
                   for name in self.LAYERS]
        snapshots = [(client, name, client.get_configuration(timeout=2)['enabled'])
                     for client, name in clients]
        with self.lock:
            try:
                for client, name, enabled in snapshots:
                    self.saved.append((client, name, enabled))
                    client.update_configuration(dict(enabled=False))
                # Disabling input alone leaves old marks. Reset sensor buffers
                # and master maps; static layers retain their source map.
                rospy.ServiceProxy('/move_base/clear_costmaps', Empty)()
                self.notify(startup_obstacle_ignore_active=True,
                    startup_obstacle_ignore_seconds=self.SECONDS,
                    startup_obstacle_restore_epoch_s=time.time()+self.SECONDS,
                    startup_obstacle_restore_error='')
                self.timer = threading.Timer(self.SECONDS, self._expire)
                self.timer.daemon = True
                self.timer.start()
            except Exception:
                self.restore()
                raise

    def _expire(self):
        try:
            self.restore()
        except Exception as exc:
            rospy.logerr('startup obstacle restore: %s', exc)

    def restore(self):
        with self.lock:
            if self.timer:
                self.timer.cancel()
                self.timer = None
            pending = []
            errors = []
            for client, name, enabled in self.saved:
                try:
                    client.update_configuration(dict(enabled=enabled))
                except Exception as exc:
                    pending.append((client, name, enabled))
                    errors.append(name+': '+str(exc))
            self.saved = pending
            self.notify(startup_obstacle_ignore_active=bool(pending),
                        startup_obstacle_restore_error='; '.join(errors))
            if errors:
                if not rospy.is_shutdown():
                    self.timer = threading.Timer(.25, self._expire)
                    self.timer.daemon = True
                    self.timer.start()
                raise RuntimeError('; '.join(errors))
