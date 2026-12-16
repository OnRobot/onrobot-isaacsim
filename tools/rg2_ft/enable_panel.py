"""Import from Isaac Sim after adding the repository root to sys.path; starts no simulation."""
import asyncio
from pathlib import Path
import omni.kit.app

FOLDER = Path(__file__).resolve().parent / 'exts'

async def enable_rg2ft_panel():
    app = omni.kit.app.get_app()
    manager = app.get_extension_manager()
    manager.add_path(str(FOLDER))
    for _ in range(3):
        await app.next_update_async()
    assert manager.set_extension_enabled_immediate('onrobot.rg2ft.panel', True), 'Could not enable RG2-FT Controller'
    from rg2ft_panel import extension
    extension.CURRENT.show()

rg2ft_panel_task = asyncio.ensure_future(enable_rg2ft_panel())
