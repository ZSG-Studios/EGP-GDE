#include "gpui_host.h"

#include "gpui.h"

#include <algorithm>
#include <math.h>

namespace gde_gpui {

using namespace gpui;

namespace {

static App *g_shared_app = nullptr;
static unsigned g_app_users = 0;
static bool g_shutdown_requested = false;
static bool g_shutting_down = false;

// App/window storage must outlive host operations that can invoke user adapters.
// A callback entered by an external platform pump may only request teardown;
// the next host operation/pump is the safe point that completes it.
struct SharedAppScope {
	bool drain;
	explicit SharedAppScope(bool p_drain = true) : drain(p_drain) { ++g_app_users; }
	~SharedAppScope() {
		--g_app_users;
		if (drain && g_app_users == 0 && g_shutdown_requested && !g_shutting_down) {
			GpuiHostWindow::shutdown_shared_app();
		}
	}
};

// View entity hosted inside each GpuiHostWindow. Delegates rendering to the
// attached GpuiViewAdapter when present, otherwise renders the built-in
// Hello World view (Div + TextEl + ButtonEl with click counter).
struct AdapterViewEntity {
	godot::GpuiViewAdapter *adapter = nullptr;
	int click_count = 0;

	static void OnHelloClick(AdapterViewEntity *self, Ctx *cx, const ClickEvent *) {
		if (!self) {
			return;
		}
		self->click_count++;
		logf("GpuiView: Hello World button clicked (%d)", self->click_count);
		Notify(cx);
	}

	static El *Render(AdapterViewEntity *self, Ctx *cx) {
		SharedAppScope callback(false);
		const int clicks = self ? self->click_count : 0;
		godot::GpuiViewAdapter *adapter = self ? self->adapter : nullptr;
		if (adapter) {
			El *custom = adapter->Render(cx);
			if (custom) {
				return custom;
			}
		}
		const Theme &th = ThemeNow(cx->app);
		Str label = clicks > 0
				? StrDup(cx->a, fmt("Hello, World! (Clicked %d)", clicks))
				: StrL("Hello, World!");
		return Div(cx->a)
				->FlexCol()
				->SizeFull()
				->Gap(8)
				->ItemsCenter()
				->JustifyCenter()
				->Bg(th.tokens.background)
				->Child(TextEl(cx->a, label)->Font(16)->Fg(th.foreground))
				->Child(ButtonEl(cx->a, 1, StrL("Let's Go!"), BtnKind::Primary)
								->OnClick(Listen(cx, &AdapterViewEntity::OnHelloClick)));
	}
};

#if GPUI_OS_WINDOWS
typedef UINT(WINAPI *GetDpiForWindowFn)(HWND);

static float get_hwnd_dpi(HWND hwnd) {
	static GetDpiForWindowFn fn = nullptr;
	static bool looked_up = false;
	if (!looked_up) {
		looked_up = true;
		HMODULE user32 = GetModuleHandleW(L"user32.dll");
		if (user32) {
			fn = (GetDpiForWindowFn)GetProcAddress(user32, "GetDpiForWindow");
		}
	}
	if (fn && hwnd) {
		UINT dpi = fn(hwnd);
		if (dpi > 0) {
			return (float)dpi;
		}
	}
	return 96.f;
}
#endif

} // namespace

struct GpuiHostWindow::Impl {
	static Impl *live_head;
	static App *ensure_shared_app();

	Window *win = nullptr;
	Entity<AdapterViewEntity> view_entity = {};
	EntityId root_entity = {};
	godot::GpuiViewAdapter *adapter = nullptr;
	HostRect last_rect = {};
	bool last_visible = false;
	float last_dip_w = 0.f;
	float last_dip_h = 0.f;
	Impl *live_next = nullptr;
	bool registered = false;

	void register_live() {
		if (registered) {
			return;
		}
		live_next = live_head;
		live_head = this;
		registered = true;
	}

	void unregister_live() {
		if (!registered) {
			return;
		}
		Impl **cur = &live_head;
		while (*cur) {
			if (*cur == this) {
				*cur = live_next;
				break;
			}
			cur = &(*cur)->live_next;
		}
		live_next = nullptr;
		registered = false;
	}

	void drop_entities(App *app) {
		if (!app) {
			root_entity = {};
			view_entity = {};
			return;
		}
		if (root_entity.IsValid()) {
			EntityDrop(app, root_entity);
			root_entity = {};
		}
		if (view_entity.id.IsValid()) {
			EntityDrop(app, view_entity.id);
			view_entity = {};
		}
	}

	void on_external_window_closed() {
		win = nullptr;
		last_visible = false;
		last_rect = {};
		last_dip_w = 0.f;
		last_dip_h = 0.f;
		drop_entities(g_shared_app);
	}

	void notify_resize_if_changed(float dip_w, float dip_h) {
		if (dip_w == last_dip_w && dip_h == last_dip_h) {
			return;
		}
		last_dip_w = dip_w;
		last_dip_h = dip_h;
		if (adapter && dip_w > 0.f && dip_h > 0.f) {
			SharedAppScope callback(false);
			adapter->OnResize(dip_w, dip_h);
		}
	}

	HostError finish_open(App *app, Window *opened, float dip_w, float dip_h, bool visible) {
		SharedAppScope operation;
		notify_resize_if_changed(dip_w, dip_h);
		auto unchanged = [&] {
			return !g_shutdown_requested && g_shared_app == app && win == opened && !opened->closed;
		};
		if (!unchanged()) {
			return HostError::WindowCreateFailed;
		}
		AppInvalidate(opened);
		if (visible) {
			AppPump(app);
		}
		return unchanged() ? HostError::Ok : HostError::WindowCreateFailed;
	}

	static void on_any_window_closed(void *, Window *closed_win) {
		if (!closed_win) {
			return;
		}
		for (Impl *it = live_head; it; it = it->live_next) {
			if (it->win == closed_win) {
				it->on_external_window_closed();
				break;
			}
		}
	}

	static void close_all_live(App *app) {
		for (Impl *it = live_head; it; it = it->live_next) {
			if (it->win) {
				Window *w = it->win;
				it->win = nullptr;
				if (!w->closed) {
					AppQuit(w);
				}
				it->drop_entities(app);
			}
		}
	}
};

GpuiHostWindow::Impl *GpuiHostWindow::Impl::live_head = nullptr;

App *GpuiHostWindow::Impl::ensure_shared_app() {
	if (g_shutdown_requested || g_shutting_down) {
		return nullptr;
	}
	if (g_shared_app) {
		return g_shared_app;
	}
	App *app = AppNew();
	if (!app) {
		return nullptr;
	}
	app->quitOnLastWindowClose = false;
	component::Init(app);
	ThemeSet(app, ThemeMode::Light);
	AppOnWindowClosed(app, &Impl::on_any_window_closed, nullptr);
	g_shared_app = app;
	return g_shared_app;
}

// ─── DefaultHelloView (shared with standalone tests) ─────────────────────────

void DefaultHelloView::OnGo(DefaultHelloView *self, Ctx *cx, const ClickEvent *) {
	if (!self) {
		return;
	}
	self->click_count++;
	log(StrL("Clicked!"));
	if (cx) {
		Notify(cx);
	}
}

El *DefaultHelloView::Render(DefaultHelloView *self, Ctx *cx) {
	const Theme &th = ThemeNow(cx->app);
	Str label = (self && self->click_count > 0)
			? StrDup(cx->a, fmt("Hello, World! (Clicked %d)", self->click_count))
			: StrL("Hello, World!");
	return Div(cx->a)
			->FlexCol()
			->SizeFull()
			->Gap(8)
			->ItemsCenter()
			->JustifyCenter()
			->Bg(th.tokens.background)
			->Child(TextEl(cx->a, label)->Font(16)->Fg(th.foreground))
			->Child(ButtonEl(cx->a, 1, StrL("Let's Go!"), BtnKind::Primary)
							->OnClick(Listen(cx, &DefaultHelloView::OnGo)));
}

// ─── GpuiHostWindow ──────────────────────────────────────────────────────────

GpuiHostWindow::GpuiHostWindow() : impl_(new Impl()) {
	impl_->register_live();
}

GpuiHostWindow::~GpuiHostWindow() {
	if (impl_) {
		close();
		impl_->unregister_live();
		delete impl_;
		impl_ = nullptr;
	}
}

HostError GpuiHostWindow::open(const char *title_utf8, uint64_t native_parent_handle,
		HostRect client_px_rect, bool visible) {
	SharedAppScope operation;
	if (!impl_) {
		return HostError::InitFailed;
	}
	if (is_open()) {
		return HostError::AlreadyOpen;
	}

#if GPUI_OS_WINDOWS
	HWND parent_hwnd = reinterpret_cast<HWND>(static_cast<uintptr_t>(native_parent_handle));
	if (!parent_hwnd || !IsWindow(parent_hwnd)) {
		return HostError::InvalidParent;
	}

	App *app = Impl::ensure_shared_app();
	if (!app) {
		return HostError::InitFailed;
	}

	Entity<AdapterViewEntity> entity = EntityNew<AdapterViewEntity>(app);
	if (AdapterViewEntity *view = entity.Get(app)) {
		view->adapter = impl_->adapter;
	}

	int px_w = client_px_rect.w > 0 ? client_px_rect.w : 1;
	int px_h = client_px_rect.h > 0 ? client_px_rect.h : 1;
	float dpi = get_hwnd_dpi(parent_hwnd);
	int dip_w = std::max(1, (int)lroundf((float)px_w * 96.f / dpi));
	int dip_h = std::max(1, (int)lroundf((float)px_h * 96.f / dpi));

	WinOpts opts = {};
	opts.frameless = true;
	opts.resizable = false;
	opts.show = false;
	opts.focus = false;
	opts.activatable = true;

	Str title = (title_utf8 && title_utf8[0]) ? Str(title_utf8) : StrL("GPUI");
	Window *win = KitOpenWindow(app, title, dip_w, dip_h, entity.id, opts);
	if (!win) {
		EntityDrop(app, entity.id);
		return HostError::WindowCreateFailed;
	}

	HWND child_hwnd = static_cast<HWND>(PlatWindowHandle(win));
	if (!child_hwnd || !IsWindow(child_hwnd)) {
		EntityId root_id = win->root;
		AppQuit(win);
		if (root_id.IsValid()) {
			EntityDrop(app, root_id);
		}
		EntityDrop(app, entity.id);
		return HostError::WindowCreateFailed;
	}

	// Convert top-level WS_POPUP window to WS_CHILD before SetParent per Win32 docs.
	LONG_PTR style = GetWindowLongPtrW(child_hwnd, GWL_STYLE);
	style &= ~(LONG_PTR)(WS_POPUP | WS_CAPTION | WS_THICKFRAME |
			WS_MINIMIZEBOX | WS_MAXIMIZEBOX | WS_SYSMENU |
			WS_BORDER | WS_DLGFRAME);
	style |= (LONG_PTR)(WS_CHILD | WS_CLIPSIBLINGS | WS_CLIPCHILDREN);
	SetWindowLongPtrW(child_hwnd, GWL_STYLE, style);

	LONG_PTR ex_style = GetWindowLongPtrW(child_hwnd, GWL_EXSTYLE);
	ex_style &= ~(LONG_PTR)(WS_EX_APPWINDOW | WS_EX_TOOLWINDOW | WS_EX_TOPMOST);
	SetWindowLongPtrW(child_hwnd, GWL_EXSTYLE, ex_style);

	SetLastError(0);
	HWND prev_parent = SetParent(child_hwnd, parent_hwnd);
	DWORD reparent_err = GetLastError();
	if (!prev_parent && reparent_err != 0) {
		EntityId root_id = win->root;
		AppQuit(win);
		if (root_id.IsValid()) {
			EntityDrop(app, root_id);
		}
		EntityDrop(app, entity.id);
		return HostError::ReparentFailed;
	}

	bool show_now = visible && client_px_rect.w > 0 && client_px_rect.h > 0;
	UINT swp_flags = SWP_FRAMECHANGED | SWP_NOACTIVATE |
			(show_now ? SWP_SHOWWINDOW : SWP_HIDEWINDOW);
	SetWindowPos(child_hwnd, HWND_TOP, client_px_rect.x, client_px_rect.y,
			px_w, px_h, swp_flags);

	impl_->win = win;
	impl_->view_entity = entity;
	impl_->root_entity = win->root;
	impl_->last_rect = {client_px_rect.x, client_px_rect.y, px_w, px_h};
	impl_->last_visible = show_now;

	float actual_dpi = get_hwnd_dpi(child_hwnd);
	return impl_->finish_open(app, win, (float)px_w * 96.f / actual_dpi,
			(float)px_h * 96.f / actual_dpi, show_now);
#else
	// Linux (X11 XReparentWindow) and macOS (NSView subview embedding) seams
	// remain unimplemented/unverified on this Windows host.
	(void)title_utf8;
	(void)native_parent_handle;
	(void)client_px_rect;
	(void)visible;
	return HostError::Unavailable;
#endif
}

void GpuiHostWindow::close() {
	SharedAppScope operation;
	if (!impl_) {
		return;
	}
	Window *win = impl_->win;
	impl_->win = nullptr;
	impl_->last_visible = false;
	impl_->last_rect = {};
	impl_->last_dip_w = 0.f;
	impl_->last_dip_h = 0.f;

	if (win && !win->closed) {
		AppQuit(win);
	}
	impl_->drop_entities(g_shared_app);
	if (g_shared_app) {
		// Drain ReapClosedWindows posted by WindowClosed.
		ExecDrain();
	}
}

bool GpuiHostWindow::is_open() const {
	if (g_shutdown_requested || g_shutting_down) {
		return false;
	}
	if (!impl_ || !impl_->win) {
		return false;
	}
	if (impl_->win->closed || !impl_->win->plat) {
		return false;
	}
#if GPUI_OS_WINDOWS
	HWND hwnd = static_cast<HWND>(PlatWindowHandle(impl_->win));
	return hwnd != nullptr && IsWindow(hwnd) != FALSE;
#else
	return true;
#endif
}

void GpuiHostWindow::set_adapter(godot::GpuiViewAdapter *adapter) {
	SharedAppScope operation;
	if (!impl_) {
		return;
	}
	impl_->adapter = adapter;
	if (g_shared_app && impl_->view_entity.id.IsValid()) {
		if (AdapterViewEntity *view = impl_->view_entity.Get(g_shared_app)) {
			view->adapter = adapter;
		}
	}
	if (adapter && impl_->last_dip_w > 0.f && impl_->last_dip_h > 0.f) {
		SharedAppScope callback(false);
		adapter->OnResize(impl_->last_dip_w, impl_->last_dip_h);
	}
	if (is_open()) {
		notify();
	}
}

godot::GpuiViewAdapter *GpuiHostWindow::get_adapter() const {
	return impl_ ? impl_->adapter : nullptr;
}

void GpuiHostWindow::notify() {
	SharedAppScope operation;
	if (!is_open() || !g_shared_app) {
		return;
	}
	if (impl_->view_entity.id.IsValid()) {
		Ctx cx = {g_shared_app, impl_->win, nullptr, impl_->view_entity.id, 0};
		Notify(&cx);
	}
	AppInvalidate(impl_->win);
}

void GpuiHostWindow::set_bounds(HostRect client_px_rect, bool visible) {
	SharedAppScope operation;
	if (!is_open()) {
		return;
	}
#if GPUI_OS_WINDOWS
	HWND hwnd = static_cast<HWND>(PlatWindowHandle(impl_->win));
	if (!hwnd || !IsWindow(hwnd)) {
		return;
	}
	bool show_now = visible && client_px_rect.w > 0 && client_px_rect.h > 0;
	int px_w = client_px_rect.w > 0 ? client_px_rect.w : 1;
	int px_h = client_px_rect.h > 0 ? client_px_rect.h : 1;

	bool rect_changed = client_px_rect.x != impl_->last_rect.x ||
			client_px_rect.y != impl_->last_rect.y ||
			px_w != impl_->last_rect.w ||
			px_h != impl_->last_rect.h;
	bool vis_changed = show_now != impl_->last_visible;

	if (!rect_changed && !vis_changed) {
		return;
	}

	if (!show_now) {
		if (impl_->last_visible) {
			ShowWindow(hwnd, SW_HIDE);
			impl_->last_visible = false;
		}
		if (rect_changed) {
			SetWindowPos(hwnd, nullptr, client_px_rect.x, client_px_rect.y,
					px_w, px_h, SWP_NOACTIVATE | SWP_NOZORDER);
			impl_->last_rect = {client_px_rect.x, client_px_rect.y, px_w, px_h};
		}
		return;
	}

	UINT flags = SWP_NOACTIVATE | SWP_NOZORDER;
	if (!impl_->last_visible) {
		flags |= SWP_SHOWWINDOW;
	}
	SetWindowPos(hwnd, nullptr, client_px_rect.x, client_px_rect.y,
			px_w, px_h, flags);
	impl_->last_rect = {client_px_rect.x, client_px_rect.y, px_w, px_h};
	bool became_visible = !impl_->last_visible;
	impl_->last_visible = true;

	App *app = g_shared_app;
	Window *resized = impl_->win;
	float dpi = get_hwnd_dpi(hwnd);
	impl_->notify_resize_if_changed((float)px_w * 96.f / dpi,
			(float)px_h * 96.f / dpi);
	if (became_visible && !g_shutdown_requested && g_shared_app == app && impl_->win == resized && is_open()) {
		AppInvalidate(resized);
	}
#else
	(void)client_px_rect;
	(void)visible;
#endif
}

void GpuiHostWindow::set_visible(bool visible) {
	if (!is_open()) {
		return;
	}
	set_bounds(impl_->last_rect, visible);
}

uint64_t GpuiHostWindow::native_handle() const {
	if (!is_open()) {
		return 0;
	}
	return static_cast<uint64_t>(
			reinterpret_cast<uintptr_t>(PlatWindowHandle(impl_->win)));
}

gpui::Window *GpuiHostWindow::gpui_window() const {
	return is_open() ? impl_->win : nullptr;
}

void GpuiHostWindow::dip_size(float *out_w, float *out_h) const {
	if (out_w) {
		*out_w = impl_ ? impl_->last_dip_w : 0.f;
	}
	if (out_h) {
		*out_h = impl_ ? impl_->last_dip_h : 0.f;
	}
}

gpui::App *GpuiHostWindow::shared_app() {
	return g_shared_app;
}

bool GpuiHostWindow::pump() {
	SharedAppScope operation;
	if (!g_shared_app) {
		return false;
	}
	return AppPump(g_shared_app);
}

void GpuiHostWindow::shutdown_shared_app() {
	if (!g_shared_app || g_shutting_down) {
		return;
	}
	g_shutdown_requested = true;
	if (g_app_users != 0) {
		return;
	}
	g_shutting_down = true;
	App *app = g_shared_app;
	g_shared_app = nullptr;
	Impl::close_all_live(app);
	AppQuitAll(app);
	AppPump(app);
	AppFree(app);
	g_shutdown_requested = false;
	g_shutting_down = false;
}

} // namespace gde_gpui
