// A small right-click menu for the 3D view: one open at a time, closed by Esc, a press outside it, or an item.
const EDGE_PX = 8;

let closeOpenMenu = null;

function closeSceneMenu() {
  closeOpenMenu?.();
}

// items: [{ label, action }]. In full screen only the full-screen element renders, so the menu goes inside it.
export function openSceneMenu(x, y, items) {
  closeSceneMenu();
  const menu = document.createElement('div');
  menu.className = 'scene-menu';
  menu.setAttribute('role', 'menu');
  for (const { label, action } of items) {
    const item = document.createElement('button');
    item.type = 'button';
    item.setAttribute('role', 'menuitem');
    item.textContent = label;
    item.addEventListener('click', () => {
      closeSceneMenu();
      action();
    });
    menu.append(item);
  }
  (document.fullscreenElement ?? document.body).append(menu);
  const { width, height } = menu.getBoundingClientRect();
  menu.style.left = `${Math.max(EDGE_PX, Math.min(x, window.innerWidth - width - EDGE_PX))}px`;
  menu.style.top = `${Math.max(EDGE_PX, Math.min(y, window.innerHeight - height - EDGE_PX))}px`;

  const onKey = e => {
    if (e.key === 'Escape') closeSceneMenu();
  };
  const onPress = e => {
    if (!menu.contains(e.target)) closeSceneMenu();
  };
  document.addEventListener('keydown', onKey);
  document.addEventListener('pointerdown', onPress, true);
  window.addEventListener('blur', closeSceneMenu);
  closeOpenMenu = () => {
    document.removeEventListener('keydown', onKey);
    document.removeEventListener('pointerdown', onPress, true);
    window.removeEventListener('blur', closeSceneMenu);
    menu.remove();
    closeOpenMenu = null;
  };
  menu.querySelector('button')?.focus();
}
