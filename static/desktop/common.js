// Shared by the desktop app's pages: JSON in and out of Studio's server, errors as {success: false}.
export async function api(path) {
  try {
    const res = await fetch(path);
    return await res.json();
  } catch (e) {
    return { success: false, message: e.message };
  }
}

export async function post(path, body = {}) {
  try {
    const res = await fetch(path, {
      method: 'POST',
      headers: { 'content-type': 'application/json' },
      body: JSON.stringify(body),
    });
    return await res.json().catch(() => ({ success: false, message: `${path} failed (${res.status})` }));
  } catch (e) {
    return { success: false, message: e.message };
  }
}
