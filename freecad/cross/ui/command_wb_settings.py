from __future__ import annotations

from pathlib import Path

import FreeCADGui as fcgui
import FreeCAD as fc

try:
    from PySide import QtCore, QtGui, QtWidgets
except ImportError:
    from PySide6 import QtCore, QtGui, QtWidgets

from ..freecad_utils import warn
from ..gui_utils import tr
from ..wb_gui_utils import WbSettingsGetter
from ..wb_utils import set_workbench_param, get_workbench_param
from .. import wb_globals
from ..LLM_providers import (
    AVAILABLE_PROVIDERS,
    PROVIDER_OPENAI,
    PROVIDER_GOOGLE,
    PROVIDER_ANTHROPIC,
    PROVIDER_OPENROUTER,
    PROVIDER_OLLAMA,
    PROVIDER_ROUTERAI,
    get_current_provider,
    set_current_provider,
    get_openai_api_key,
    set_openai_api_key,
    get_openai_model,
    set_openai_model,
    get_google_api_key,
    set_google_api_key,
    get_google_model,
    set_google_model,
    get_anthropic_api_key,
    set_anthropic_api_key,
    get_anthropic_model,
    set_anthropic_model,
    get_openrouter_api_key,
    set_openrouter_api_key,
    get_openrouter_model,
    set_openrouter_model,
    get_ollama_model,
    set_ollama_model,
    get_routerai_api_key,
    set_routerai_api_key,
    get_routerai_model,
    set_routerai_model,
    DEFAULT_OPENAI_MODEL,
    DEFAULT_GOOGLE_MODEL,
    DEFAULT_ANTHROPIC_MODEL,
    DEFAULT_OPENROUTER_MODEL,
    DEFAULT_OLLAMA_MODEL,
    DEFAULT_ROUTERAI_MODEL,
)


def _warn_if_not_workspace(path: str, gui: bool = True):
    p = Path(path)
    if not (p / 'install/setup.bash').exists():
        warn(f'{path} does not appear to be a valid ROS workspace', gui)


class LLMSettingsDialog(QtWidgets.QDialog):
    """Dialog for configuring LLM providers."""
    
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setWindowTitle("LLM Provider Settings (OPTIONAL)")
        self.setModal(True)
        self.resize(520, 480)
        self._provider_fields: dict[str, list[QtWidgets.QLineEdit]] = {}
        self._field_bindings: list[tuple[QtWidgets.QLineEdit, callable, callable]] = []
        self._setup_ui()
        self._load_settings()

    def _add_provider_fields(
        self,
        layout: QtWidgets.QFormLayout,
        provider: str,
        label_prefix: str,
        default_model: str,
        get_model,
        set_model,
        get_key=None,
        set_key=None,
    ) -> None:
        """Register model (and optional API key) inputs for a provider."""
        model_edit = QtWidgets.QLineEdit()
        model_edit.setPlaceholderText(default_model)
        layout.addRow(f"{label_prefix} Model:", model_edit)
        fields = [model_edit]
        self._field_bindings.append((model_edit, get_model, set_model))

        if get_key is not None and set_key is not None:
            key_edit = QtWidgets.QLineEdit()
            key_edit.setEchoMode(QtWidgets.QLineEdit.Password)
            layout.addRow(f"{label_prefix} API Key:", key_edit)
            fields.append(key_edit)
            self._field_bindings.append((key_edit, get_key, set_key))

        self._provider_fields[provider] = fields

    def _setup_ui(self):
        """Set up the dialog interface."""
        layout = QtWidgets.QVBoxLayout()
        layout.setSpacing(10)
        layout.setContentsMargins(15, 15, 15, 15)

        # Provider selection
        provider_group = QtWidgets.QGroupBox("LLM Provider")
        provider_layout = QtWidgets.QFormLayout()

        self.provider_combo = QtWidgets.QComboBox()
        self.provider_combo.addItems(AVAILABLE_PROVIDERS)
        provider_layout.addRow("Provider:", self.provider_combo)

        provider_group.setLayout(provider_layout)
        layout.addWidget(provider_group)

        # Model settings
        models_group = QtWidgets.QGroupBox("Model Settings")
        models_layout = QtWidgets.QFormLayout()

        self._add_provider_fields(
            models_layout, PROVIDER_OPENAI, "OpenAI (ChatGPT)", DEFAULT_OPENAI_MODEL,
            get_openai_model, set_openai_model, get_openai_api_key, set_openai_api_key,
        )
        self._add_provider_fields(
            models_layout, PROVIDER_GOOGLE, "Google (Gemini)", DEFAULT_GOOGLE_MODEL,
            get_google_model, set_google_model, get_google_api_key, set_google_api_key,
        )
        self._add_provider_fields(
            models_layout, PROVIDER_ANTHROPIC, "Anthropic (Claude)", DEFAULT_ANTHROPIC_MODEL,
            get_anthropic_model, set_anthropic_model, get_anthropic_api_key, set_anthropic_api_key,
        )
        self._add_provider_fields(
            models_layout, PROVIDER_OPENROUTER, "OpenRouter", DEFAULT_OPENROUTER_MODEL,
            get_openrouter_model, set_openrouter_model, get_openrouter_api_key, set_openrouter_api_key,
        )
        self._add_provider_fields(
            models_layout, PROVIDER_OLLAMA, "Ollama", DEFAULT_OLLAMA_MODEL,
            get_ollama_model, set_ollama_model,
        )
        self._add_provider_fields(
            models_layout, PROVIDER_ROUTERAI, "RouterAI", DEFAULT_ROUTERAI_MODEL,
            get_routerai_model, set_routerai_model, get_routerai_api_key, set_routerai_api_key,
        )

        models_group.setLayout(models_layout)
        layout.addWidget(models_group)

        # Connect provider change to update visibility
        self.provider_combo.currentTextChanged.connect(self._on_provider_changed)

        # Buttons
        button_layout = QtWidgets.QHBoxLayout()
        button_layout.addStretch()

        self.save_button = QtWidgets.QPushButton("Save")
        self.save_button.clicked.connect(self.accept)
        button_layout.addWidget(self.save_button)

        self.cancel_button = QtWidgets.QPushButton("Cancel")
        self.cancel_button.clicked.connect(self.reject)
        button_layout.addWidget(self.cancel_button)

        layout.addLayout(button_layout)

        self.setLayout(layout)

    def _on_provider_changed(self, provider: str):
        """Update UI based on selected provider."""
        for p, fields in self._provider_fields.items():
            enabled = (p == provider)
            for field in fields:
                field.setEnabled(enabled)

    def _load_settings(self):
        """Load current settings into the dialog."""
        current_provider = get_current_provider()
        index = self.provider_combo.findText(current_provider)
        if index >= 0:
            self.provider_combo.setCurrentIndex(index)

        for field, getter, _ in self._field_bindings:
            field.setText(getter())

        self._on_provider_changed(current_provider)

    def save_settings(self):
        """Save settings from the dialog."""
        set_current_provider(self.provider_combo.currentText())
        for field, _, setter in self._field_bindings:
            setter(field.text())


class WbSettingsGetterWithLLM(WbSettingsGetter):
    """Extended settings getter that includes LLM settings button."""
    
    def _on_form_loaded(self):
        """Hook called after form is loaded but before exec_()."""
        self.form.button_llm_settings.clicked.connect(
            self._on_llm_settings_clicked
        )
    
    def _on_llm_settings_clicked(self):
        """Handle LLM settings button click."""
        llm_dialog = LLMSettingsDialog(self.form)
        if llm_dialog.exec_():
            llm_dialog.save_settings()


class _WbSettingsCommand:
    """The command definition to set up the workbench."""

    def GetResources(self):
        return {
            'Pixmap': 'wb_settings.svg',
            'MenuText': tr('Workbench settings'),
            'Accel': 'W, S',
            'ToolTip': tr('Workbench settings'),
        }

    def IsActive(self):
        return True

    def Activated(self):
        settings_getter = WbSettingsGetterWithLLM(wb_globals.g_ros_workspace)
        if settings_getter.get_settings():
            wb_globals.g_ros_workspace = settings_getter.ros_workspace
            set_workbench_param(wb_globals.PREF_VHACD_PATH, str(settings_getter.vhacd_path))
            set_workbench_param(wb_globals.PREF_OVERCROSS_TOKEN, str(settings_getter.overcross_token))
            set_workbench_param(wb_globals.PREF_ALIGN_Z_AXIS_LCS, settings_getter.align_z_axis_lcs)


fcgui.addCommand('WbSettings', _WbSettingsCommand())
