import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    SetEnvironmentVariable,
    Shutdown,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _env_path(var_name, *paths):
    entries = [p for p in os.environ.get(var_name, '').split(os.pathsep) if p]
    for path in paths:
        if path and path not in entries:
            entries.append(path)
    return os.pathsep.join(entries)


def _as_bool(value):
    return str(value).strip().lower() in ('1', 'true', 'yes', 'y', 'on')


def _normalize_credential(value):
    value = str(value).strip().lower()
    if value in ('handicapped', 'disabled', 'accessible', '장애인'):
        return 'handicapped'
    return 'general'


def _pick_korean_font(tk_font):
    candidates = (
        'Noto Sans CJK KR',
        'Noto Sans KR',
        'NanumGothic',
        'Nanum Gothic',
        'UnDotum',
        'Malgun Gothic',
        'AppleGothic',
    )
    families = set(tk_font.families())
    for candidate in candidates:
        if candidate in families:
            return candidate
    return 'TkDefaultFont'


def _show_config_gui(default_credential, default_yolo_model):
    config = {
        'user_credential': _normalize_credential(default_credential),
        'yolo_model': default_yolo_model,
        'cancelled': False,
    }

    if os.name != 'nt' and not os.environ.get('DISPLAY'):
        print('[parking_sim] DISPLAY가 없어 설정 GUI를 건너뜁니다.')
        return config

    try:
        import tkinter as tk
        import tkinter.font as tk_font
        from tkinter import filedialog, ttk
    except Exception as exc:
        print(f'[parking_sim] tkinter를 사용할 수 없어 설정 GUI를 건너뜁니다: {exc}')
        return config

    # ── 색상 팔레트 ───────────────────────────────────────────────────────
    C = {
        'header_bg':   '#0f172a',   # 짙은 남색
        'header_fg':   '#f8fafc',   # 거의 흰색
        'sub_fg':      '#94a3b8',   # 연회색 서브타이틀
        'body_bg':     '#ffffff',   # 콘텐츠 흰 배경
        'card_bg':     '#f1f5f9',   # 카드 배경
        'card_border': '#e2e8f0',   # 카드 테두리
        'accent':      '#2563eb',   # 파란 강조색
        'accent_hover':'#1d4ed8',
        'text':        '#1e293b',   # 기본 텍스트
        'muted':       '#64748b',   # 흐린 텍스트
        'btn_cancel':  '#e2e8f0',   # 취소 버튼 배경
        'btn_cancel_fg':'#475569',
        'radio_sel':   '#dbeafe',   # 선택된 라디오 카드
        'radio_border':'#93c5fd',
    }

    root = tk.Tk()
    root.title('Autonomous Parking')
    root.resizable(False, False)
    root.configure(bg=C['body_bg'])

    font_family = _pick_korean_font(tk_font)
    F = {
        'head_title': (font_family, 15, 'bold'),
        'head_sub':   (font_family, 9),
        'section':    (font_family, 9, 'bold'),
        'body':       (font_family, 10),
        'radio':      (font_family, 10, 'bold'),
        'radio_sub':  (font_family, 9),
        'label':      (font_family, 9, 'bold'),
        'btn':        (font_family, 10, 'bold'),
        'btn_sm':     (font_family, 9, 'bold'),
    }

    for font_name in (
        'TkDefaultFont', 'TkTextFont', 'TkMenuFont',
        'TkHeadingFont', 'TkCaptionFont', 'TkSmallCaptionFont',
        'TkIconFont', 'TkTooltipFont',
    ):
        try:
            tk_font.nametofont(font_name).configure(family=font_family)
        except tk.TclError:
            pass

    credential_var = tk.StringVar(value=config['user_credential'])
    yolo_var = tk.StringVar(value=config['yolo_model'])

    # ── 헤더 배너 ─────────────────────────────────────────────────────────
    header = tk.Frame(root, bg=C['header_bg'], padx=24, pady=20)
    header.pack(fill='x')
    tk.Label(
        header, text='Autonomous Parking', font=F['head_title'],
        bg=C['header_bg'], fg=C['header_fg'], anchor='w',
    ).pack(fill='x')
    tk.Label(
        header, text='시뮬레이션 시작 전 슬롯 조건을 선택하세요', font=F['head_sub'],
        bg=C['header_bg'], fg=C['sub_fg'], anchor='w',
    ).pack(fill='x', pady=(4, 0))

    # ── 구분선 ────────────────────────────────────────────────────────────
    tk.Frame(root, bg=C['accent'], height=3).pack(fill='x')

    # ── 콘텐츠 영역 ───────────────────────────────────────────────────────
    body = tk.Frame(root, bg=C['body_bg'], padx=24, pady=20)
    body.pack(fill='both')

    # 섹션 레이블
    tk.Label(
        body, text='주차 슬롯 유형', font=F['section'],
        bg=C['body_bg'], fg=C['muted'], anchor='w',
    ).pack(fill='x', pady=(0, 8))

    # ── 라디오 카드 빌더 ──────────────────────────────────────────────────
    def make_radio_card(parent, value, title, desc):
        def refresh_border(v=None):
            sel = credential_var.get() == value
            card.configure(
                bg=C['radio_sel'] if sel else C['card_bg'],
                highlightbackground=C['radio_border'] if sel else C['card_border'],
            )
            radio.configure(bg=C['radio_sel'] if sel else C['card_bg'])
            lbl_title.configure(bg=C['radio_sel'] if sel else C['card_bg'])
            lbl_desc.configure(bg=C['radio_sel'] if sel else C['card_bg'])

        card = tk.Frame(
            parent,
            bg=C['card_bg'],
            highlightthickness=1,
            highlightbackground=C['card_border'],
            padx=14, pady=12,
            cursor='hand2',
        )
        card.pack(fill='x', pady=(0, 8))

        top = tk.Frame(card, bg=card['bg'])
        top.pack(fill='x')

        radio = tk.Radiobutton(
            top, variable=credential_var, value=value,
            bg=card['bg'], activebackground=card['bg'],
            command=lambda: [credential_var.set(value), refresh_border()],
            bd=0, highlightthickness=0,
        )
        radio.pack(side='left')

        lbl_title = tk.Label(
            top, text=title, font=F['radio'],
            bg=card['bg'], fg=C['text'], anchor='w',
        )
        lbl_title.pack(side='left', padx=(4, 0))

        lbl_desc = tk.Label(
            card, text=desc, font=F['radio_sub'],
            bg=card['bg'], fg=C['muted'], anchor='w', wraplength=360, justify='left',
        )
        lbl_desc.pack(fill='x', padx=(24, 0), pady=(4, 0))

        for widget in (card, top, lbl_title, lbl_desc):
            widget.bind('<Button-1>', lambda e: [credential_var.set(value), refresh_border()])

        credential_var.trace_add('write', lambda *_: refresh_border())
        refresh_border()

    make_radio_card(
        body, 'general',
        '일반 슬롯',
        '장애인 전용 슬롯은 후보에서 제외하고 일반 슬롯에 주차합니다.',
    )
    make_radio_card(
        body, 'handicapped',
        '장애인 전용 슬롯 우선',
        '빈 장애인 전용 슬롯을 먼저 선택하고, 없으면 일반 슬롯을 이용합니다.',
    )

    # ── 구분선 ────────────────────────────────────────────────────────────
    tk.Frame(body, bg=C['card_border'], height=1).pack(fill='x', pady=(8, 16))

    # ── YOLO 모델 경로 ────────────────────────────────────────────────────
    tk.Label(
        body, text='YOLOv8 모델 경로', font=F['label'],
        bg=C['body_bg'], fg=C['muted'], anchor='w',
    ).pack(fill='x', pady=(0, 6))

    model_row = tk.Frame(body, bg=C['body_bg'])
    model_row.pack(fill='x')

    style = ttk.Style(root)
    style.configure('Model.TEntry', padding=6)
    model_entry = ttk.Entry(model_row, textvariable=yolo_var, width=38, style='Model.TEntry')
    model_entry.pack(side='left', fill='x', expand=True)

    def _btn_hover(btn, bg_on, bg_off, fg_on=None, fg_off=None):
        btn.bind('<Enter>', lambda e: btn.configure(
            bg=bg_on, **(({'fg': fg_on}) if fg_on else {})))
        btn.bind('<Leave>', lambda e: btn.configure(
            bg=bg_off, **(({'fg': fg_off}) if fg_off else {})))

    browse_btn = tk.Button(
        model_row, text='찾기', font=F['btn_sm'],
        bg=C['btn_cancel'], fg=C['btn_cancel_fg'],
        relief='flat', padx=12, pady=5, cursor='hand2',
        command=lambda: yolo_var.set(
            filedialog.askopenfilename(
                title='YOLOv8 모델 선택',
                filetypes=(('PyTorch model', '*.pt'), ('All files', '*.*')),
            ) or yolo_var.get()
        ),
    )
    browse_btn.pack(side='left', padx=(8, 0))
    _btn_hover(browse_btn, '#cbd5e1', C['btn_cancel'])

    tk.Label(
        body,
        text='비워두면 slot_metadata.yaml 메타데이터를 사용합니다.',
        font=F['radio_sub'], bg=C['body_bg'], fg=C['muted'], anchor='w',
    ).pack(fill='x', pady=(6, 0))

    # ── 하단 버튼 행 ──────────────────────────────────────────────────────
    tk.Frame(root, bg=C['card_border'], height=1).pack(fill='x')

    btn_row = tk.Frame(root, bg=C['body_bg'], padx=24, pady=16)
    btn_row.pack(fill='x')

    def start():
        config['user_credential'] = credential_var.get()
        config['yolo_model'] = yolo_var.get().strip()
        config['cancelled'] = False
        root.destroy()

    def cancel():
        config['cancelled'] = True
        root.destroy()

    cancel_btn = tk.Button(
        btn_row, text='취소', font=F['btn'],
        bg=C['btn_cancel'], fg=C['btn_cancel_fg'],
        relief='flat', padx=20, pady=8, cursor='hand2',
        command=cancel,
    )
    cancel_btn.pack(side='right', padx=(8, 0))
    _btn_hover(cancel_btn, '#cbd5e1', C['btn_cancel'])

    start_btn = tk.Button(
        btn_row, text='시뮬레이션 시작', font=F['btn'],
        bg=C['accent'], fg='#ffffff',
        relief='flat', padx=20, pady=8, cursor='hand2',
        command=start,
    )
    start_btn.pack(side='right')
    _btn_hover(start_btn, C['accent_hover'], C['accent'])

    root.bind('<Return>', lambda e: start())
    root.bind('<Escape>', lambda e: cancel())
    root.protocol('WM_DELETE_WINDOW', cancel)
    root.update_idletasks()
    x = (root.winfo_screenwidth() // 2) - (root.winfo_width() // 2)
    y = (root.winfo_screenheight() // 2) - (root.winfo_height() // 2)
    root.geometry(f'+{x}+{y}')
    root.mainloop()
    return config


def _launch_setup(context, *args, **kwargs):
    pkg_dir = get_package_share_directory('autonomous_parking')
    gazebo_ros_dir = get_package_share_directory('gazebo_ros')

    world_file = os.path.join(pkg_dir, 'worlds', 'parking_lot.world')
    models_path = os.path.join(pkg_dir, 'models')
    gazebo_model_path = '/usr/share/gazebo-11/models'
    gazebo_resource_path = '/usr/share/gazebo-11'

    user_credential = LaunchConfiguration('user_credential').perform(context)
    yolo_model = LaunchConfiguration('yolo_model').perform(context)
    show_config_gui = LaunchConfiguration('show_config_gui').perform(context)

    if _as_bool(show_config_gui):
        config = _show_config_gui(user_credential, yolo_model)
        if config['cancelled']:
            return [
                LogInfo(msg='Parking setup GUI cancelled. Launch stopped.'),
                Shutdown(reason='Parking setup cancelled'),
            ]
        user_credential = config['user_credential']
        yolo_model = config['yolo_model']

    yolo_msg = yolo_model if yolo_model else 'YAML metadata fallback'

    nav2_params = os.path.join(pkg_dir, 'config', 'nav2_params.yaml')

    return [
        LogInfo(
            msg=(
                f'Parking config: user_credential={user_credential}, '
                f'yolo_model={yolo_msg}'
            )
        ),

        # Gazebo model & resource paths
        SetEnvironmentVariable(
            'GAZEBO_MODEL_PATH',
            _env_path('GAZEBO_MODEL_PATH', gazebo_model_path, models_path),
        ),
        SetEnvironmentVariable(
            'GAZEBO_RESOURCE_PATH',
            _env_path('GAZEBO_RESOURCE_PATH', gazebo_resource_path, pkg_dir),
        ),

        # Gazebo with parking lot world (ego_hatchback included in world)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros_dir, 'launch', 'gazebo.launch.py')
            ),
            launch_arguments={'world': world_file}.items(),
        ),

        # ── Nav2 stack ────────────────────────────────────────────────────
        # controller → /cmd_vel → cmd_vel_relay → /ego/cmd_vel
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[nav2_params],
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[nav2_params],
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[nav2_params],
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[nav2_params],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_nav',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'autostart': True,
                'node_names': [
                    'controller_server',
                    'planner_server',
                    'behavior_server',
                    'bt_navigator',
                ],
            }],
        ),

        # lidar_link TF: planar_move는 odom→chassis만 발행, chassis→lidar_link는 별도 필요
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='lidar_link_tf',
            arguments=['0', '0', '1.5', '0', '0', '0', 'chassis', 'lidar_link'],
        ),

        # cmd_vel_relay: Nav2 /cmd_vel → /ego/cmd_vel
        Node(
            package='autonomous_parking',
            executable='cmd_vel_relay',
            name='cmd_vel_relay',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),

        # ── Parking stack ─────────────────────────────────────────────────
        # 1. Vision node — camera + YOLO (falls back to YAML if no model)
        Node(
            package='autonomous_parking',
            executable='vision_node',
            name='vision_node',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'yolo_model': yolo_model,
            }],
        ),

        # 2. Decision node — credential-based slot selection
        Node(
            package='autonomous_parking',
            executable='decision_node',
            name='decision_node',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'user_credential': user_credential,
            }],
        ),

        # 3. Parking controller — Nav2 goal + direct control for parking
        Node(
            package='autonomous_parking',
            executable='parking_node',
            name='parking_node',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
    ]


def generate_launch_description():
    # user_credential: 'general' (default) or 'handicapped'
    credential_arg = DeclareLaunchArgument(
        'user_credential',
        default_value='general',
        description='User parking credential: general | handicapped',
    )

    # Optional YOLOv8 model path (leave empty to use YAML ground truth)
    yolo_model_arg = DeclareLaunchArgument(
        'yolo_model',
        default_value='',
        description='Path to YOLOv8 .pt model file (empty = yaml fallback)',
    )

    show_config_gui_arg = DeclareLaunchArgument(
        'show_config_gui',
        default_value='true',
        description='Show startup settings GUI before launching simulation',
    )

    return LaunchDescription([
        credential_arg,
        yolo_model_arg,
        show_config_gui_arg,
        OpaqueFunction(function=_launch_setup),
    ])
