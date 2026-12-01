#include <QApplication>
#include <QCheckBox>
#include <QColor>
#include <QCloseEvent>
#include <QComboBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFontDatabase>
#include <QFormLayout>
#include <QFrame>
#include <QGuiApplication>
#include <QHBoxLayout>
#include <QHostAddress>
#include <QImage>
#include <QInputDialog>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QClipboard>
#include <QPaintEvent>
#include <QPainter>
#include <QMenu>
#include <QNetworkAccessManager>
#include <QNetworkProxy>
#include <QNetworkReply>
#include <QPlainTextEdit>
#include <QPalette>
#include <QPointer>
#include <QProcess>
#include <QPushButton>
#include <QRegularExpression>
#include <QScreen>
#include <QScrollBar>
#include <QSettings>
#include <QSpinBox>
#include <QSplitter>
#include <QStandardPaths>
#include <QTcpServer>
#include <QTextCharFormat>
#include <QTabWidget>
#include <QTimer>
#include <QToolButton>
#include <QTextCursor>
#include <QToolTip>
#include <QUrlQuery>
#include <QUuid>
#include <QVBoxLayout>
#include <functional>

#include "safety_tuning.hpp"

// 显示 SSH 远端命令的输出，并把提示符后的输入交给 Client。
class Terminal : public QPlainTextEdit {
public:
  std::function<void(const QString &)> onCommand;
  std::function<void()> onInterrupt;

  explicit Terminal(QWidget *parent = nullptr) : QPlainTextEdit(parent) {
    setObjectName("output");
    setReadOnly(true);
    setTextInteractionFlags(Qt::TextSelectableByMouse | Qt::TextSelectableByKeyboard);
    setAcceptDrops(false);
    viewport()->setAcceptDrops(false);
    setMaximumBlockCount(2000);
    setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOn);
    base_.setForeground(QColor("#263548"));
    connect(&blink_, &QTimer::timeout, this, [this] {
      blinkOn_ = !blinkOn_;
      if (hasFocus()) viewport()->update(cursorRect());
    });
    blink_.start(530);
  }

  void setPrompt(const QString &text) { prompt_ = text; }
  void setTestPrompt(bool enabled, const QString &text = "cmd>", bool acceptEmpty = false) {
    testPrompt_ = enabled;
    testPromptText_ = text;
    acceptEmptyInput_ = acceptEmpty;
    resetHistoryPosition();
  }
  void waitForOutput() {
    if (ready_) {
      auto cursor = promptCursor_;
      cursor.movePosition(QTextCursor::End, QTextCursor::KeepAnchor);
      cursor.removeSelectedText();
    }
    ready_ = false;
    busy_ = true;
    resetHistoryPosition();
  }
  void reset() {
    ready_ = busy_ = false;
    promptCursor_ = {};
    clear();
    resetHistoryPosition();
  }
  void showNotice(const QString &text) {
    reset();
    writeText(text, base_);
  }
  void showPrompt() { finish(); }
  void writeData(QString data) {
    if (!data.endsWith('\n')) data += '\n';
    ansi(data);
  }
  void finish(const QString &prefill = {}) {
    if (ready_) return;
    busy_ = false;
    const auto prompt = (testPrompt_ ? testPromptText_ : prompt_) + " ";
    writeText(prompt, promptFormat());
    promptCursor_ = QTextCursor(document());
    promptCursor_.movePosition(QTextCursor::End);
    promptCursor_.setPosition(promptCursor_.position() - prompt.size());
    promptLength_ = prompt.size();
    ready_ = true;
    if (!textCursor().hasSelection() || !prefill.isEmpty()) moveCursor(QTextCursor::End);
    if (!prefill.isEmpty()) insertInput(prefill);
  }

protected:
  void paintEvent(QPaintEvent *event) override {
    QPlainTextEdit::paintEvent(event);
    if (!ready_ || !hasFocus() || !blinkOn_ || textCursor().hasSelection()) return;
    auto rect = cursorRect();
    rect.setWidth(2);
    QPainter(viewport()).fillRect(rect, QColor("#263548"));
  }

  void keyPressEvent(QKeyEvent *key) override {
    if (key->matches(QKeySequence::Copy)) {
      if (textCursor().hasSelection()) copy();
      else if (busy_ && onInterrupt) onInterrupt();
      return;
    }
    if (!ready_) {
      QPlainTextEdit::keyPressEvent(key);
      return;
    }
    if (key->modifiers() == Qt::ControlModifier && key->key() == Qt::Key_L) {
      const auto draft = commandText();
      reset();
      finish();
      insertInput(draft);
      return;
    }
    switch (key->key()) {
      case Qt::Key_Up: recall(-1); return;
      case Qt::Key_Down: recall(1); return;
      case Qt::Key_Left:
        if (!textCursor().hasSelection() && textCursor().position() == inputStart()) return;
        break;
      case Qt::Key_Return:
      case Qt::Key_Enter:
        if (!testPrompt_ && key->modifiers().testFlag(Qt::ShiftModifier)) insertInput("\n");
        else submit();
        return;
      case Qt::Key_Home:
      case Qt::Key_End: {
        auto cursor = textCursor();
        cursor.setPosition(key->key() == Qt::Key_Home ? inputStart() : document()->characterCount() - 1,
                           key->modifiers().testFlag(Qt::ShiftModifier) ? QTextCursor::KeepAnchor : QTextCursor::MoveAnchor);
        setTextCursor(cursor);
        return;
      }
      case Qt::Key_Backspace:
      case Qt::Key_Delete: {
        auto cursor = inputCursor();
        if (cursor.hasSelection()) cursor.removeSelectedText();
        else if (key->key() == Qt::Key_Delete) cursor.deleteChar();
        else if (cursor.position() > inputStart()) cursor.deletePreviousChar();
        setTextCursor(cursor);
        return;
      }
      default: break;
    }
    if (key->matches(QKeySequence::Paste)) {
      insertInput(QApplication::clipboard()->text());
    } else if (!key->text().isEmpty() && key->text().front().isPrint() &&
               !key->modifiers().testFlag(Qt::ControlModifier)) {
      insertInput(key->text());
    } else {
      QPlainTextEdit::keyPressEvent(key);
    }
  }

private:
  int inputStart() const { return promptCursor_.position() + promptLength_; }

  // 光标选中旧输出时还能复制，编辑命令时只允许更改提示符后面的文字。
  QTextCursor inputCursor() const {
    auto cursor = textCursor();
    if (cursor.selectionStart() < inputStart()) cursor.movePosition(QTextCursor::End);
    return cursor;
  }

  void insertInput(QString text) {
    text.replace("\r\n", "\n").replace('\r', '\n');
    if (testPrompt_) text.replace('\n', ' ');
    auto cursor = inputCursor();
    cursor.insertText(text, base_);
    setTextCursor(cursor);
    ensureCursorVisible();
  }

  QString commandText() const {
    auto cursor = promptCursor_;
    cursor.setPosition(inputStart());
    cursor.movePosition(QTextCursor::End, QTextCursor::KeepAnchor);
    return cursor.selectedText().replace(QChar::ParagraphSeparator, '\n');
  }

  QStringList &history() {
    if (acceptEmptyInput_) return collectorHistory_;
    return testPrompt_ ? testHistory_ : shellHistory_;
  }

  void resetHistoryPosition() {
    historyIndex_ = history().size();
    draft_.clear();
  }

  void recall(int step) {
    const auto &entries = history();
    if (historyIndex_ == entries.size()) draft_ = commandText();
    historyIndex_ = qBound(qsizetype(0), historyIndex_ + step, entries.size());
    auto cursor = promptCursor_;
    cursor.setPosition(inputStart());
    cursor.movePosition(QTextCursor::End, QTextCursor::KeepAnchor);
    setTextCursor(cursor);
    insertInput(historyIndex_ == entries.size() ? draft_ : entries[historyIndex_]);
  }

  void submit() {
    const auto command = commandText();
    const bool empty = command.trimmed().isEmpty();
    if ((!empty || acceptEmptyInput_) && !onCommand) return;
    ready_ = false;
    writeText("\n", base_);
    if (empty && !acceptEmptyInput_) {
      finish();
      return;
    }
    if (!empty) {
      auto &entries = history();
      if (entries.isEmpty() || entries.last() != command) entries.append(command);
      if (entries.size() > 100) entries.removeFirst();
    }
    waitForOutput();
    onCommand(command);
  }

  static QTextCharFormat promptFormat() {
    QTextCharFormat format;
    format.setForeground(QColor("#177643"));
    format.setFontWeight(QFont::DemiBold);
    return format;
  }

  void writeText(const QString &text, const QTextCharFormat &format) {
    auto *scroll = verticalScrollBar();
    const bool follow = scroll->value() == scroll->maximum() && !textCursor().hasSelection();
    QTextCursor cursor = ready_ ? promptCursor_ : QTextCursor(document());
    if (!ready_) cursor.movePosition(QTextCursor::End);
    cursor.insertText(text, format);
    if (follow) scroll->setValue(scroll->maximum());
  }

  // 远端输出可能带终端颜色控制码，转换成 Qt 的文字格式再显示。
  void ansi(const QString &data) {
    QTextCharFormat format;
    format.setForeground(QColor("#263548"));
    auto *scroll = verticalScrollBar();
    const bool follow = scroll->value() == scroll->maximum() && !textCursor().hasSelection();
    QTextCursor cursor = ready_ ? promptCursor_ : QTextCursor(document());
    if (!ready_) cursor.movePosition(QTextCursor::End);
    int i = 0;
    while (i < data.size()) {
      if (data[i] == QChar(0x1b)) {
        if (i + 1 < data.size() && data[i + 1] == '[') {
          int j = i + 2;
          QString params;
          while (j < data.size() && (data[j].isDigit() || data[j] == ';')) params += data[j++];
          if (j < data.size()) {
            if (data[j] == 'm') applySgr(params, format);
            i = j + 1;
            continue;
          }
        } else if (i + 1 < data.size() && data[i + 1] == ']') {
          int j = i + 2;
          while (j < data.size() && data[j] != QChar(7)) ++j;
          i = j + 1;
          continue;
        }
        ++i;
        continue;
      }
      const int start = i;
      while (i < data.size() && data[i] != QChar(0x1b)) ++i;
      cursor.insertText(data.mid(start, i - start), format);
    }
    if (follow) scroll->setValue(scroll->maximum());
  }

  static void applySgr(const QString &params, QTextCharFormat &format) {
    const auto parts = params.isEmpty() ? QStringList{"0"} : params.split(';');
    for (const auto &part : parts) {
      bool ok = false;
      const int code = part.isEmpty() ? 0 : part.toInt(&ok);
      if (!ok) continue;
      if (code == 0) {
        format = QTextCharFormat();
        format.setForeground(QColor("#263548"));
      } else if (code == 1) {
        format.setFontWeight(QFont::Bold);
      } else if (code == 22) {
        format.setFontWeight(QFont::Normal);
      } else if (code == 3) {
        format.setFontItalic(true);
      } else if (code == 23) {
        format.setFontItalic(false);
      } else if (code == 4) {
        format.setFontUnderline(true);
      } else if (code == 24) {
        format.setFontUnderline(false);
      } else if (code == 39) {
        format.setForeground(QColor("#263548"));
      } else if (code >= 30 && code <= 37) {
        static const char *colors[] = {"#384657", "#a92738", "#217043", "#875900",
                                       "#1b55a7", "#79418c", "#166477", "#435164"};
        format.setForeground(QColor(colors[code - 30]));
      } else if (code >= 90 && code <= 97) {
        static const char *bright[] = {"#586478", "#ae283d", "#187943", "#906000",
                                       "#205fc0", "#854799", "#197488", "#263548"};
        format.setForeground(QColor(bright[code - 90]));
      }
    }
  }

  QString prompt_{"$"};
  QString testPromptText_{"cmd>"};
  QString draft_;
  QStringList shellHistory_, testHistory_, collectorHistory_;
  qsizetype historyIndex_{0};
  bool busy_{false};
  bool ready_{false};
  bool testPrompt_{false};
  bool acceptEmptyInput_{false};
  QTextCursor promptCursor_;
  int promptLength_{0};
  bool blinkOn_{true};
  QTimer blink_;
  QTextCharFormat base_;
};

// Windows 客户端。HTTP 负责预览和设置，另一条 SSH 会话负责执行手动输入的命令。
class Client : public QWidget {
public:
  Client() {
    setObjectName("root");
    setWindowTitle("工创赛客户端");
    setMinimumSize(520, 340);
    http_.setProxy(QNetworkProxy::NoProxy);
    ssh_.setProcessChannelMode(QProcess::MergedChannels);
    shell_.setProcessChannelMode(QProcess::MergedChannels);
    collector_.setProcessChannelMode(QProcess::MergedChannels);

    auto *layout = new QVBoxLayout(this);
    layout->setContentsMargins(12, 10, 12, 12);
    layout->setSpacing(8);

    auto *bar = new QFrame;
    bar->setObjectName("card");
    auto *connection = new QHBoxLayout(bar);
    connection->setContentsMargins(10, 6, 10, 6);
    connection->setSpacing(8);
    auto *caption = new QLabel("输入源");
    caption->setObjectName("caption");
    inputSource_->setObjectName("inputSource");
    inputSource_->addItem("香橙派", "pi");
    inputSource_->addItem("文件夹", "folder");
    inputSource_->addItem("仿真", "sim");
    mode_->addItems({"pio", "pio-relay", "pio-wired"});
    connect_->setObjectName("primary");
    status_->setObjectName("status");
    connection->addWidget(caption);
    connection->addWidget(inputSource_);
    connection->addSpacing(8);
    connection->addWidget(new QLabel("香橙派 SSH"));
    connection->addWidget(mode_, 0);
    connection->addWidget(connect_);
    auto *tests = new QMenu(previewStart_);
    auto *trackTest = tests->addAction("track_test_node", this, [this] { runPreview("start track"); });
    tests->addSeparator();
    auto *getobjTest = tests->addAction("getobj_test_node", this, [this] { runPreview("start getobj"); });
    auto *startGetobj = tests->addAction("start grab", this, [this] { runPreview("start-getobj"); });
    auto *stopGetobj = tests->addAction("stop grab", this, [this] { runPreview("stop-getobj"); });
    auto *resetGetobj = tests->addAction("reset grab", this, [this] { runPreview("reset-getobj"); });
    tests->addSeparator();
    auto *cameraTest = tests->addAction("camera_test_node", this, [this] { runPreview("start camera_test"); });
    auto *collectorTest = tests->addAction("DataCollector");
    auto *serialTest = tests->addAction("serial_test_node");
    tests->addSeparator();
    tests->addAction("结束测试", this, [this] {
      if (collectorTest_) stopCollectorTest();
      else if (serialTest_) execute("quit");
      else runPreview("start preview");
    });
    connect(tests, &QMenu::aboutToShow, this, [this, trackTest, getobjTest, startGetobj, stopGetobj, resetGetobj, cameraTest, collectorTest, serialTest] {
      for (auto *action : {trackTest, getobjTest, startGetobj, stopGetobj, resetGetobj, cameraTest, collectorTest, serialTest})
        action->setEnabled(!interactiveTest());
    });
    previewStart_->setObjectName("testMenu");
    previewStart_->setText("测试节点  ▼");
    tests->setObjectName("testChoices");
    previewStart_->setMenu(tests);
    previewStart_->setPopupMode(QToolButton::InstantPopup);
    connection->addWidget(previewStart_);
    auto *safetyMode = new QCheckBox("安全区调试");
    connection->addWidget(safetyMode);
    connection->addSpacing(6);
    connection->addWidget(status_, 1);
    layout->addWidget(bar);

    auto *split = new QSplitter(Qt::Horizontal);
    split->setChildrenCollapsible(false);
    split->setHandleWidth(8);

    auto *left = new QFrame;
    left->setObjectName("card");
    auto *preview = new QVBoxLayout(left);
    preview->setContentsMargins(10, 10, 10, 10);
    preview->setSpacing(8);
    stageLabel_->setObjectName("stage");
    stageLabel_->setWordWrap(true);
    preview->addWidget(stageLabel_);
    noteLabel_->setObjectName("note");
    noteLabel_->setWordWrap(true);
    noteLabel_->setTextInteractionFlags(Qt::TextSelectableByMouse);
    noteLabel_->setVisible(false);
    preview->addWidget(noteLabel_);
    safety_ = new SafetyTuning(http_);
    preview->addWidget(safety_, 1);
    auto *settings = new QHBoxLayout;
    settings->setSpacing(8);
    confidence_->setRange(0., 1.);
    confidence_->setDecimals(2);
    confidence_->setSingleStep(.05);
    confidence_->setValue(.6);
    settings->addWidget(new QLabel("YOLO 置信度"));
    settings->addWidget(confidence_);
    settings->addWidget(apply_);
    taskTeam_->addItem("红方", "red");
    taskTeam_->addItem("蓝方", "blue");
    settings->addWidget(taskTeam_);
    settings->addWidget(prepareTask_);
    settings->addWidget(startTask_);
    settings->addWidget(resetTask_);
    connect(prepareTask_, &QPushButton::clicked, this, [this] {
      runPreview(QStringLiteral("start task %1").arg(taskTeam_->currentData().toString()));
    });
    connect(startTask_, &QPushButton::clicked, this, [this] { runPreview("start-task"); });
    connect(resetTask_, &QPushButton::clicked, this, [this] { runPreview("reset-task"); });
    settings->addStretch();
    preview->addLayout(settings);

    auto *right = new QFrame;
    right->setObjectName("terminal");
    auto *terminal = new QVBoxLayout(right);
    terminal->setContentsMargins(12, 10, 12, 10);
    terminal->setSpacing(0);
    auto fixed = QFontDatabase::systemFont(QFontDatabase::FixedFont);
    fixed.setPointSize(11);
    term_->setFont(fixed);
    terminal->addWidget(term_, 1);

    split->addWidget(left);
    auto *rightTabs = new QTabWidget;
    rightTabs->setObjectName("rightTabs");
    rightTabs->addTab(right, "终端");
    connect(collectorTest, &QAction::triggered, this, [this, rightTabs] {
      rightTabs->setCurrentIndex(0);
      startCollectorTest();
    });
    connect(serialTest, &QAction::triggered, this, [this, rightTabs] {
      rightTabs->setCurrentIndex(0);
      startSerialTest("/dev/ttyS6");
    });
    auto *serialPage = new QWidget;
    serialPage->setObjectName("serialPage");
    auto *serialLayout = new QVBoxLayout(serialPage);
    serialLayout->setContentsMargins(14, 14, 14, 14);
    serialLabel_->setObjectName("serialStatus");
    serialLayout->addWidget(serialLabel_);
    auto *serialFields = new QFormLayout;
    serialFields->setHorizontalSpacing(14);
    serialFields->setVerticalSpacing(8);
    serialFields->addRow("队伍", teamLabel_);
    serialFields->addRow("导航角度", angleLabel_);
    for (auto *label : {teamLabel_, angleLabel_}) {
      label->setObjectName("serialValue");
      label->setTextInteractionFlags(Qt::TextSelectableByMouse);
      label->setWordWrap(true);
    }
    serialLayout->addLayout(serialFields);
    auto *serialTools = new QHBoxLayout;
    serialDirection_->addItems({"全部", "TX", "RX"});
    serialCommand_->addItems({"全部", "00", "01", "02", "03", "04", "05", "06", "07", "08"});
    serialFormat_->addItems({"可读", "HEX"});
    serialTools->addWidget(new QLabel("方向"));
    serialTools->addWidget(serialDirection_);
    serialTools->addWidget(new QLabel("命令"));
    serialTools->addWidget(serialCommand_);
    serialTools->addWidget(new QLabel("显示"));
    serialTools->addWidget(serialFormat_);
    serialTools->addStretch(1);
    serialTools->addWidget(serialClear_);
    serialLayout->addLayout(serialTools);
    connect(serialDirection_, &QComboBox::currentTextChanged, this, [this] { renderSerial(); });
    connect(serialCommand_, &QComboBox::currentTextChanged, this, [this] { renderSerial(); });
    connect(serialFormat_, &QComboBox::currentTextChanged, this, [this] { renderSerial(); });
    connect(serialClear_, &QPushButton::clicked, this, [this] {
      // 只清显示和本地缓存；seq 保留，所以旧帧不会在下一次轮询又冒出来。
      serialLines_.clear();
      renderSerial();
    });
    serialFrames_->setReadOnly(true);
    serialFrames_->setLineWrapMode(QPlainTextEdit::NoWrap);
    serialFrames_->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOn);
    serialFrames_->setObjectName("serialFrames");
    serialFrames_->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    serialLayout->addWidget(serialFrames_, 1);
    rightTabs->addTab(serialPage, "串口");
    const int hsvTab = rightTabs->addTab(safety_->controlsPage(), "HSV 调色");
    connect(safetyMode, &QCheckBox::toggled, this, [this, rightTabs, hsvTab](bool enabled) {
      safety_->setSafetyEnabled(enabled);
      QSettings().setValue("safety/enabled/" + inputSource_->currentData().toString(), enabled);
      if (!enabled && rightTabs->currentIndex() == hsvTab) rightTabs->setCurrentIndex(0);
    });
    connect(safetyMode, &QCheckBox::clicked, rightTabs, [rightTabs, hsvTab](bool enabled) {
      if (enabled) rightTabs->setCurrentIndex(hsvTab);
    });
    connect(rightTabs, &QTabWidget::currentChanged, safetyMode, [safetyMode, hsvTab](int index) {
      if (index == hsvTab) safetyMode->setChecked(true);
    });
    split->addWidget(rightTabs);
    split->setStretchFactor(0, 3);
    split->setStretchFactor(1, 2);
    split->setSizes({360, 220});
    layout->addWidget(split, 1);

    QSettings saved;
    const int savedSource = inputSource_->findData(saved.value("input/source", "pi"));
    inputSource_->setCurrentIndex(qMax(0, savedSource));
    const int savedMode = mode_->findText(saved.value("connection/alias", "pio").toString());
    mode_->setCurrentIndex(savedMode < 0 ? 0 : savedMode);
    if (mode_->currentText().startsWith("pio"))
      term_->setPrompt("orangepi@orangepi5plus:~$");
    term_->showNotice("未连接");
    const auto loadSafetyMode = [this, safetyMode] {
      const auto source = inputSource_->currentData().toString();
      safetyMode->setChecked(QSettings().value("safety/enabled/" + source, source != "sim").toBool());
    };
    connect(inputSource_, &QComboBox::currentIndexChanged, this, [this, loadSafetyMode] {
      selectInputSource();
      loadSafetyMode();
    });
    loadSafetyMode();
    connect(mode_, &QComboBox::currentTextChanged, this, [](const QString &alias) {
      QSettings().setValue("connection/alias", alias);
    });
    connect(connect_, &QPushButton::clicked, this, [this] {
      if (active_) disconnectServer();
      else connectServer();
    });
    connect(&poll_, &QTimer::timeout, this, [this] { poll(); });
    connect(apply_, &QPushButton::clicked, this, [this] { apply(); });
    term_->onCommand = [this](const QString &text) { execute(text); };
    term_->onInterrupt = [this] {
      if (collectorTest_) stopCollectorTest();
      else shell_.write("\x03", 1);
    };
    connect(&ssh_, &QProcess::readyRead, this, [this] {
      const auto text = QString::fromUtf8(ssh_.readAll()).trimmed();
      if (!text.isEmpty()) sshError_ = text;
    });
    connect(&ssh_, &QProcess::started, this, [this] {
      updateControls();
      if (!shellReady_) term_->showNotice("连接中…");
      who_.start(sshPath_, sshArgs_ + QStringList{"--", target_, "whoami; hostname"});
    });
    connect(&who_, &QProcess::finished, this, [this](int code, QProcess::ExitStatus) {
      if (!active_) return;
      const auto lines = QString::fromUtf8(who_.readAll()).split('\n', Qt::SkipEmptyParts);
      if (code == 0 && lines.size() >= 2)
        term_->setPrompt(lines[0].trimmed() + "@" + lines[1].trimmed() + ":~$");
      else
        term_->setPrompt(target_);
    });
    connect(&ssh_, &QProcess::finished, this, [this](int, QProcess::ExitStatus) {
      if (active_) {
        auto reason = sshError_.isEmpty() ? QString("SSH 已断开") : sshError_;
        if (target_ == "pio") reason = "无线直连失败，可检查 SSH 配置或切换 pio-wired / pio-relay · " + reason;
        disconnectServer(reason);
      }
    });
    connect(&ssh_, &QProcess::errorOccurred, this, [this](QProcess::ProcessError error) {
      if (error == QProcess::FailedToStart && active_) disconnectServer(ssh_.errorString());
    });
    // callback：SSH 有输出就读取。命令结束标记可能分几次到达，所以先攒到 shellBuffer_。
    connect(&shell_, &QProcess::readyRead, this, [this] { readShellOutput(); });
    connect(&shell_, &QProcess::finished, this, [this](int, QProcess::ExitStatus) {
      if (active_) disconnectServer("SSH 会话已断开");
    });
    connect(&collector_, &QProcess::readyRead, this, [this] { readCollectorOutput(); });
    connect(&collector_, &QProcess::finished, this, [this](int, QProcess::ExitStatus) { finishCollectorTest(); });
    connect(&collector_, &QProcess::errorOccurred, this, [this](QProcess::ProcessError error) {
      if (collectorTest_ && error == QProcess::FailedToStart) {
        term_->writeData(collector_.errorString());
        finishCollectorTest();
      }
    });
    updateControls();
    QTimer::singleShot(0, this, [this] { selectInputSource(); });
  }

protected:
  void closeEvent(QCloseEvent *event) override {
    // 关客户端时连同派上的预览服务一起停下，释放摄像头、串口和 HTTP 端口。
    stopRemotePreview();
    disconnectServer();
    shell_.kill();
    if (shell_.state() != QProcess::NotRunning) shell_.waitForFinished(500);
    if (ssh_.state() != QProcess::NotRunning) ssh_.waitForFinished(500);
    if (collector_.state() != QProcess::NotRunning) collector_.waitForFinished(500);
    QWidget::closeEvent(event);
  }

private:
  QUrl url(const QString &path) const {
    return QUrl(QString("http://127.0.0.1:%1%2").arg(localPort_).arg(path));
  }

  void selectInputSource() {
    const auto source = inputSource_->currentData().toString();
    QSettings().setValue("input/source", source);
    using Source = SafetyTuning::Source;
    if (source != "pi" && active_) disconnectServer();
    safety_->setSource(source == "folder" ? Source::Folder : source == "sim" ? Source::Sim : Source::Pi);
    mode_->setVisible(source == "pi");
    connect_->setVisible(source == "pi");
    updateControls();
    stageLabel_->setVisible(source == "pi");
    if (source == "pi" && !active_) connectServer();
  }

  void updateVideoMode() {
    safety_->setServer(online_ ? url("/") : QUrl());
  }

  void updateControls() {
    const bool shellAvailable = shellReady_ && !pending_ && !interactiveTest();
    mode_->setEnabled(!active_);
    connect_->setText(active_ ? "断开" : "连接");
    previewStart_->setEnabled(shellReady_ && !pending_);
    taskTeam_->setEnabled(shellAvailable);
    prepareTask_->setEnabled(shellAvailable);
    startTask_->setEnabled(shellAvailable && online_ && videoAvailable_ && taskStage_ == "waiting_start");
    resetTask_->setEnabled(shellAvailable && online_ && taskStage_ != "preview");
    confidence_->setEnabled(online_ && hasDetector_);
    apply_->setEnabled(online_ && hasDetector_ && !setting_);
  }

  // 用当前选中的别名调用系统 OpenSSH，主机、用户名和密钥等由本机 SSH 配置决定。
  void connectServer() {
    if (ssh_.state() != QProcess::NotRunning) {
      status_->setText("正在关闭上一条 SSH 连接，请稍后再试");
      return;
    }
    sshPath_ = QStandardPaths::findExecutable("ssh");
    if (sshPath_.isEmpty()) {
      status_->setText("系统中未找到 OpenSSH 客户端");
      return;
    }
    QTcpServer local;
    if (!local.listen(QHostAddress::LocalHost)) {
      status_->setText(local.errorString());
      return;
    }
    localPort_ = local.serverPort();
    local.close();
    target_ = mode_->currentText();
    previewRequested_ = false;
    sshError_.clear();
    // 只保留最近一条连接的终端记录。收到输出就写入，排查时可以直接读取。
    const auto logDir = QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation);
    terminalLog_.close();
    if (!logDir.isEmpty() && QDir().mkpath(logDir)) {
      terminalLog_.setFileName(logDir + "/ssh-terminal.log");
      if (terminalLog_.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        logTerminal(("SSH " + target_ + "\n").toUtf8());
      }
    }

    QSettings saved;
    saved.setValue("connection/alias", target_);
    active_ = true;
    status_->setText("正在连接 " + target_);
    updateControls();
    // 把电脑上的临时端口转发到派上的 127.0.0.1:18080。下面的 HTTP 请求只访问这个本地端口。
    ssh_.start(sshPath_, sshArgs_ + QStringList{"-o", "ExitOnForwardFailure=yes",
      "-o", "ServerAliveInterval=10", "-o", "ServerAliveCountMax=2",
      "-N", "-L", QString("127.0.0.1:%1:127.0.0.1:18080").arg(localPort_),
      "--", target_});
    shellBuffer_.clear();
    pending_ = false;
    shellReady_ = false;
    const auto nonce = QUuid::createUuid().toString(QUuid::Id128).toLatin1();
    const QByteArray done = "__GC_DONE_" + nonce + "__";
    const QByteArray password = "__GC_SUDO_" + nonce + "__";
    shellDone_ = '\x1f' + done;
    sudoPrompt_ = '\x1f' + password;
    const auto remoteShell = QStringLiteral(
      "stty -echo -onlcr; export TERM=dumb PS1='' PS2='' PAGER=cat SYSTEMD_PAGER=cat; "
      "export SUDO_PROMPT=\"$(printf '\\037%2')\"; "
      "export PROMPT_COMMAND='printf \"\\n\\037%1%s\\n\" \"$?\"'; "
      "exec bash --noprofile --norc --noediting -i").arg(QString::fromLatin1(done), QString::fromLatin1(password));
    shell_.start(sshPath_, sshArgs_ + QStringList{"-tt", "--", target_, remoteShell});
    poll_.start(750);
    poll();
  }

  // 关闭客户端前停掉派上的预览/测试服务。下次连接时 /status 失败会自动 ensure-preview。
  void stopRemotePreview() {
    if (!active_ || target_.isEmpty() || sshPath_.isEmpty()) return;
    QProcess stop;
    stop.start(sshPath_, sshArgs_ + QStringList{"-o", "ConnectTimeout=2", "--", target_,
      "systemctl --user stop gongchuang-preview.service"});
    if (stop.waitForStarted(1000)) stop.waitForFinished(2500);
  }

  void disconnectServer(const QString &message = "未连接") {
    active_ = online_ = hasDetector_ = videoAvailable_ = false;
    collectorTest_ = false;
    collector_.kill();
    collectorBuffer_.clear();
    poll_.stop();
    for (const auto &reply : {statusReply_, setting_})
      if (reply) reply->abort();
    ssh_.kill();
    shell_.kill();
    who_.kill();
    pending_ = false;
    shellBuffer_.clear();
    shellReady_ = false;
    serialTest_ = false;
    closePasswordPrompt();
    serialLines_.clear();
    serialSeq_ = -1;
    renderSerial();
    term_->setPrompt("$");
    term_->setTestPrompt(false);
    term_->showNotice("未连接");
    status_->setText(message);
    stageLabel_->setText("阶段  —");
    noteLabel_->clear();
    noteLabel_->setVisible(false);
    showSerial();
    updateVideoMode();
    updateControls();
  }

  // 定时请求 /status，服务响应有效才开始接收主界面原图。
  void poll() {
    if (!active_ || statusReply_) return;
    QNetworkRequest request(url("/status"));
    request.setTransferTimeout(2500);
    auto *reply = http_.get(request);
    statusReply_ = reply;
    connect(reply, &QNetworkReply::finished, this, [this, reply] {
      statusReply_.clear();
      const auto data = QJsonDocument::fromJson(reply->readAll()).object();
      reply->deleteLater();
      if (!active_) return;
      if (reply->error() != QNetworkReply::NoError || !data.contains("jpeg_quality")) {
        online_ = videoAvailable_ = false;
        status_->setText(shellReady_ ? "等待画面服务" : "正在连接香橙派");
        stageLabel_->setText("阶段  —");
        noteLabel_->clear();
        noteLabel_->setVisible(false);
        showSerial();
        if (shellReady_ && !pending_ && !interactiveTest() && !previewRequested_) runPreview("ensure-preview");
      } else {
        const auto confidence = data.value("confidence");
        if (!hasDetector_ && confidence.isDouble()) confidence_->setValue(confidence.toDouble());
        hasDetector_ = confidence.isDouble();
        online_ = true;
        const auto task = data.value("task").toObject();
        taskStage_ = task.value("stage").toString("preview");
        noteLabel_->setText(task.value("note").toString());
        noteLabel_->setVisible(!noteLabel_->text().isEmpty());
        const auto testNode = data.value("test_node").toString();
        showSerial(data.value("serial").toObject());
        videoAvailable_ = data.value("video_available").toBool();
        const bool waiting = taskStage_ == "waiting_start" || taskStage_ == "waiting_ready";
        const auto stage = waiting ? QString(videoAvailable_ ? "等待启动" : "等待启动 · 无视频输入") : taskStage_;
        stageLabel_->setText("阶段  " + (testNode.isEmpty() ? stage : testNode));
        status_->setText(videoAvailable_ ? "已连接" : "已连接 · 最近 2 秒未收到新画面");
      }
      if (serialTest_) stageLabel_->setText("阶段  serial_test_node");
      if (collectorTest_) stageLabel_->setText("阶段  DataCollector");
      if (serialTest_ || collectorTest_) noteLabel_->setVisible(false);
      updateVideoMode();
      updateControls();
    });
  }

  void showSerial(const QJsonObject &serial = {}) {
    if (serialTest_) return;
    const bool serial_open = serial.value("open").toBool();
    serialLabel_->setText(serial_open ? "串口已打开" : "串口未打开");
    const auto team = serial.value("team").toString();
    teamLabel_->setText(serial_open && !team.isEmpty() ? (team == "red" ? "红方" : "蓝方") : "—");
    angleLabel_->setText(serial_open && serial.contains("angle_deg")
      ? QString::number(serial.value("angle_deg").toInt()) + "°" : "—");
    QStringList frames;
    for (const auto &frame : serial.value("frames").toArray()) {
      frames.append(frame.toString());
    }
    const qint64 seq = serial.value("seq").toInteger(-1);
    if (frames.isEmpty()) return;
    if (serialSeq_ >= 0 && seq >= serialSeq_) {
      // seq 是服务端累计帧数，两次轮询之间新来的帧一定在列表末尾。
      const int fresh = static_cast<int>(qMin<qint64>(seq - serialSeq_, frames.size()));
      serialLines_ += frames.mid(frames.size() - fresh);
    } else {
      serialLines_ = frames;
    }
    serialSeq_ = seq;
    trimSerialHistory();
    renderSerial();
  }

  // 帧记录通过 SSH 与命令输出一起到达，剥离后再解析 cmd> 提示符。
  bool readTestFrames() {
    bool changed = false;
    int start = shellBuffer_.indexOf('\x1e');
    while (start >= 0) {
      const int end = shellBuffer_.indexOf('\n', start + 1);
      if (end < 0) break;
      const auto line = shellBuffer_.mid(start + 1, end - start - 1);
      // 方向前缀和六个十六进制字节，共 20 个字符。
      if (line.size() == 20 && (line.startsWith("TX AA 55 ") || line.startsWith("RX AA 55 "))) {
        serialLines_.append(QString::fromLatin1(line));
        changed = true;
      }
      shellBuffer_.remove(start, end - start + 1);
      start = shellBuffer_.indexOf('\x1e', start);
    }
    if (changed) {
      trimSerialHistory();
      renderSerial();
    }
    return start < 0;
  }

  void trimSerialHistory() {
    int sent = 0, received = 0;
    for (qsizetype i = serialLines_.size(); i > 0; --i) {
      auto &count = serialLines_[i - 1].startsWith("TX ") ? sent : received;
      if (++count > 300) serialLines_.removeAt(i - 1);
    }
  }

  void renderSerial() {
    const QString direction = serialDirection_->currentText();
    const QString command = serialCommand_->currentText();
    const bool readable = serialFormat_->currentText() == "可读";
    QStringList shown;
    for (const auto &line : serialLines_) {
      if (direction != "全部" && !line.startsWith(direction + " ")) continue;
      if (command != "全部" && commandOf(line) != command) continue;
      shown.append(readable ? readableOf(line) : line);
    }
    if (shown == renderedSerialLines_) return;
    renderedSerialLines_ = shown;
    auto *scroll = serialFrames_->verticalScrollBar();
    const bool atEnd = scroll->value() == scroll->maximum();
    const auto previousPosition = scroll->value();
    serialFrames_->clear();
    QTextCursor cursor(serialFrames_->document());
    for (const auto &line : shown) {
      if (cursor.position() > 0) cursor.insertBlock();
      QTextCharFormat format;
      const bool tx = line.startsWith("TX ");
      format.setForeground(QColor(tx ? "#004BBD" : "#B41635"));
      const int prefixLength = line.indexOf(' ');
      format.setFontWeight(QFont::Bold);
      cursor.insertText(line.left(prefixLength), format);
      format.setFontWeight(QFont::Normal);
      cursor.insertText(line.mid(prefixLength), format);
    }
    if (atEnd) scroll->setValue(scroll->maximum());
    else scroll->setValue(previousPosition);
  }

  // 帧格式：TX AA 55 06 00 00 05，AA 55 后面第一个字节是命令位。
  static QString commandOf(const QString &line) {
    const auto parts = line.split(' ', Qt::SkipEmptyParts);
    const int at = parts.indexOf("AA");
    return at >= 0 && at + 2 < parts.size() ? parts[at + 2] : QString();
  }

  // TX 是发往下位机的命令，RX 是下位机反馈，两个方向的命令位含义不同。
  static QString commandName(const QString &direction, int code, const QString &hex) {
    if (direction == "TX") {
      switch (code) {
        case 1: return "STRAIGHT";
        case 2: return "TURN";
        case 3: return "GRAB";
        case 4: return "CAMERA";
        case 5: return "TURN_ANGLE";
        case 6: return "ANGLE_CALIB";
        case 7: return "STRAIGHT_DIS";
        case 8: return "STOP";
        default: break;
      }
    } else {
      switch (code) {
        case 0: return "START";
        case 1: return "ANGLE";
        case 7: return "STRAIGHT_DONE";
        default: break;
      }
    }
    return "CMD_0x" + hex;
  }

  // 可读视图：方向 + 命令英文名 + 十进制值（低字节在前，按有符号 16 位解释）。
  static QString readableOf(const QString &line) {
    const auto parts = line.split(' ', Qt::SkipEmptyParts);
    if (parts.size() < 6) return line;
    bool ok = false;
    const int code = parts[3].toInt(&ok, 16);
    if (!ok) return line;
    const int lo = parts[4].toInt(&ok, 16);
    if (!ok) return line;
    const int hi = parts[5].toInt(&ok, 16);
    if (!ok) return line;
    const int value = static_cast<qint16>(static_cast<quint16>(lo | (hi << 8)));
    return QString("%1  %2 %3").arg(parts[0], -2)
      .arg(commandName(parts[0], code, parts[3]), -12).arg(value, 6);
  }

  void apply() {
    if (!online_ || !hasDetector_ || setting_) return;
    QUrlQuery fields;
    fields.addQueryItem("confidence", QString::number(confidence_->value()));
    QNetworkRequest request(url("/settings"));
    request.setRawHeader("X-Gongchuang-Client", "qt");
    request.setHeader(QNetworkRequest::ContentTypeHeader, "application/x-www-form-urlencoded");
    request.setTransferTimeout(3000);
    auto *reply = http_.post(request, fields.toString(QUrl::FullyEncoded).toUtf8());
    setting_ = reply;
    updateControls();
    connect(reply, &QNetworkReply::finished, this, [this, reply] {
      setting_.clear();
      const auto data = QJsonDocument::fromJson(reply->readAll()).object();
      if (active_) {
        if (reply->error() == QNetworkReply::NoError) {
          if (data.value("confidence").isDouble()) confidence_->setValue(data.value("confidence").toDouble());
          apply_->setToolTip("设置已生效");
        } else {
          apply_->setToolTip(data.value("error").toString(reply->errorString()));
        }
        QToolTip::showText(apply_->mapToGlobal(QPoint(0, apply_->height())), apply_->toolTip(), apply_);
      }
      reply->deleteLater();
      updateControls();
    });
  }

  void readShellOutput() {
    auto output = shell_.readAll();
    logTerminal(output);
    shellBuffer_ += output;
    if (serialTest_ && !readTestFrames()) return;
    const auto done = shellBuffer_.indexOf(shellDone_);
    if (done >= 0) {
      const auto end = shellBuffer_.indexOf('\n', done + shellDone_.size());
      if (end < 0) return;
      const auto beforePrompt = shellBuffer_.left(done);
      shellBuffer_.remove(0, end + 1);
      if (!shellReady_) {
        shellReady_ = true;
        term_->reset();
      } else {
        pending_ = false;
        closePasswordPrompt();
        if (serialTest_) serialSeq_ = -1;
        serialTest_ = false;
        term_->setTestPrompt(false);
        if (!beforePrompt.trimmed().isEmpty()) term_->writeData(QString::fromUtf8(beforePrompt));
      }
      term_->finish();
      updateControls();
    }
    if (!shellReady_) return;
    if (pending_ && shellBuffer_.endsWith(sudoPrompt_)) {
      shellBuffer_.chop(sudoPrompt_.size());
      if (!shellBuffer_.isEmpty()) term_->writeData(QString::fromUtf8(shellBuffer_));
      shellBuffer_.clear();
      showPasswordPrompt();
      return;
    }
    // Python 的 input() 输出提示符后等待输入，此时将终端交给测试节点。
    if (serialTest_ && pending_ && shellBuffer_.endsWith("cmd> ")) {
      shellBuffer_.chop(5);
      if (!shellBuffer_.isEmpty()) term_->writeData(QString::fromUtf8(shellBuffer_));
      shellBuffer_.clear();
      pending_ = false;
      term_->setTestPrompt(true);
      term_->finish();
      updateControls();
      return;
    }
    const auto complete = shellBuffer_.lastIndexOf('\n') + 1;
    if (complete > 0) {
      term_->writeData(QString::fromUtf8(shellBuffer_.left(complete)));
      shellBuffer_.remove(0, complete);
    }
  }

  void showPasswordPrompt() {
    if (passwordDialog_) return;
    auto *dialog = new QInputDialog(this);
    passwordDialog_ = dialog;
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setWindowModality(Qt::WindowModal);
    dialog->setWindowTitle("sudo 密码");
    dialog->setLabelText("请输入香橙派账户的 sudo 密码");
    dialog->setTextEchoMode(QLineEdit::Password);
    connect(dialog, &QDialog::finished, this, [this, dialog](int result) {
      if (passwordDialog_ != dialog) return;
      passwordDialog_.clear();
      if (result == QDialog::Accepted) {
        auto password = dialog->textValue().toUtf8();
        dialog->setTextValue({});
        password += '\n';
        shell_.write(password);
        password.fill('\0');
      } else {
        shell_.write("\x03", 1);
      }
    });
    dialog->show();
  }

  void closePasswordPrompt() {
    auto dialog = passwordDialog_;
    passwordDialog_.clear();
    if (dialog) dialog->reject();
  }

  void sendShellCommand(const QString &text) {
    // PTY 按行读取。短行传输整段脚本，解码后在当前 Bash 执行，保留换行及 source 的效果。
    const auto encoded = text.toUtf8().toBase64();
    QByteArray command = "eval \"$(base64 -d <<'__GC_COMMAND__'\n";
    for (qsizetype at = 0; at < encoded.size(); at += 512) command += encoded.mid(at, 512) + '\n';
    command += "__GC_COMMAND__\n)\"\n";
    shell_.write(command);
  }

  // 远端执行完会输出 __GC_DONE__ 和退出码，收到标记后才允许输入下一条命令。
  void execute(const QString &text) {
    if (collectorTest_) {
      if (!pending_ && collector_.state() == QProcess::Running) {
        pending_ = true;
        term_->waitForOutput();
        logTerminal((collectorPrompt_ + text + "\n").toUtf8());
        collector_.write((text + "\n").toUtf8());
        updateControls();
      }
      return;
    }
    if (text.trimmed().isEmpty() || !active_ || !shellReady_ || shell_.state() != QProcess::Running || pending_) {
      term_->finish();
      return;
    }
    if (serialTest_) {
      pending_ = true;
      term_->waitForOutput();
      logTerminal(("cmd> " + text + "\n").toUtf8());
      shell_.write((text + "\n").toUtf8());
      updateControls();
      return;
    }
    auto remote = text;
    if (QRegularExpression("^ls(\\s|$)").match(text).hasMatch() && !text.contains("--color"))
      remote.replace(0, 2, "ls --color=always");
    term_->waitForOutput();
    pending_ = true;
    logTerminal(("$ " + text + "\n").toUtf8());
    updateControls();
    sendShellCommand(remote);
  }

  void startSerialTest(const QString &device) {
    if (!shellReady_ || pending_ || interactiveTest()) return;
    term_->setFocus();
    term_->waitForOutput();
    serialTest_ = pending_ = true;
    serialLines_.clear();
    renderSerial();
    serialLabel_->setText("串口测试中");
    teamLabel_->setText("—");
    angleLabel_->setText("—");
    stageLabel_->setText("阶段  serial_test_node");
    updateControls();
    // 启动命令执行完，Bash 回到提示符时再输出结束标记。
    const auto command = QStringLiteral(
      "test_ready() { [ -x \"$1/install/tests_pkg/lib/tests_pkg/serial_test_node\" ]; }; "
      "preview=$(readlink -f \"$HOME/.local/bin/gongchuang-preview\"); "
      "ws=\"${preview%/tools/preview.sh}\"; "
      "if ! test_ready \"$ws\"; then ws=\"$HOME/my_ws/gongchuang_ros2\"; fi; "
      "if ! test_ready \"$ws\"; then ws=\"$HOME/.local/share/gongchuang_ros2_sync\"; fi; "
      "if test_ready \"$ws\"; then "
      "{ ! systemctl --user is-active --quiet gongchuang-preview.service || systemctl --user stop gongchuang-preview.service; } && "
      "GONGCHUANG_SERIAL_FRAMES=1 bash \"$ws/tools/run.sh\" serial %1; "
      "else echo '请先在香橙派编译串口测试节点'; false; fi").arg(device);
    sendShellCommand(command);
  }

  bool interactiveTest() const { return serialTest_ || collectorTest_; }

  void startCollectorTest() {
    if (!shellReady_ || pending_ || interactiveTest() || collector_.state() != QProcess::NotRunning) return;
    term_->setFocus();
    term_->waitForOutput();
    collectorBuffer_.clear();
    collectorTest_ = pending_ = true;
    stageLabel_->setText("阶段  DataCollector");
    updateControls();
    // 单独的 SSH 进程允许结束采集时给节点发 EOF，右侧的普通 SSH 会话可以继续使用。
    const QString command = QStringLiteral(R"(
for ws in "$HOME/.local/share/gongchuang_ros2_current" "$HOME/my_ws/gongchuang_ros2" "$HOME/.local/share/gongchuang_ros2_sync" "$HOME/.local/share/gongchuang_ros2_preview"; do
  [ -x "$ws/install/tests_pkg/lib/tests_pkg/data_collector" ] || continue
  if ! pgrep -x camera_node >/dev/null; then
    bash "$ws/tools/preview.sh" ensure-preview </dev/null || exit $?
  fi
  domain=$(systemctl --user show gongchuang-preview.service -p Environment --value 2>/dev/null | tr ' ' '\n' | sed -n 's/^ROS_DOMAIN_ID=\([0-9][0-9]*\)$/\1/p')
  if [ -n "$domain" ]; then export ROS_DOMAIN_ID="$domain"; fi
  export FASTRTPS_DEFAULT_PROFILES_FILE="$ws/tools/preview_fastdds.xml"
  exec bash "$ws/tools/run.sh" data_collector
done
echo '请先在香橙派编译图像采集节点 data_collector'
exit 1
)");
    logTerminal("[DataCollector] 启动图像采集\n");
    collector_.start(sshPath_, sshArgs_ + QStringList{"-T", "-o", "ServerAliveInterval=10", "-o", "ServerAliveCountMax=2",
      "--", target_, command});
  }

  void readCollectorOutput() {
    const auto output = collector_.readAll();
    if (!collectorTest_) return;
    logTerminal(output);
    collectorBuffer_ += output;
    if (pending_) {
      static const QByteArray pathPrompt = "保存路径 [assets/data]> ";
      static const QByteArray namePrompt = "文件名前缀 [frame]> ";
      static const QByteArray commandPrompt = "collect> ";
      for (const auto &prompt : {pathPrompt, namePrompt, commandPrompt}) {
        const auto at = collectorBuffer_.indexOf(prompt);
        if (at < 0 || (at > 0 && collectorBuffer_[at - 1] != '\n')) continue;
        if (at > 0) term_->writeData(QString::fromUtf8(collectorBuffer_.left(at)));
        collectorBuffer_.remove(0, at + prompt.size());
        pending_ = false;
        collectorPrompt_ = QString::fromUtf8(prompt);
        term_->setTestPrompt(true, collectorPrompt_.chopped(1), true);
        term_->finish(prompt == pathPrompt ? QStringLiteral("assets/data") : QString());
        updateControls();
        break;
      }
    }
    const auto end = collectorBuffer_.lastIndexOf('\n');
    if (end >= 0) {
      term_->writeData(QString::fromUtf8(collectorBuffer_.left(end + 1)));
      collectorBuffer_.remove(0, end + 1);
    }
  }

  void stopCollectorTest() {
    pending_ = true;
    term_->waitForOutput();
    collector_.closeWriteChannel();
    updateControls();
  }

  void finishCollectorTest() {
    if (!collectorTest_) return;
    readCollectorOutput();
    collectorTest_ = pending_ = false;
    term_->waitForOutput();
    if (!collectorBuffer_.isEmpty()) term_->writeData(QString::fromUtf8(collectorBuffer_));
    collectorBuffer_.clear();
    term_->setTestPrompt(false);
    term_->finish();
    updateControls();
    poll();
  }

  void runPreview(const QString &action) {
    if (interactiveTest()) return;
    previewRequested_ = true;
    execute(QStringLiteral(
      "if [ -x \"$HOME/.local/bin/gongchuang-preview\" ]; then "
      "bash \"$HOME/.local/bin/gongchuang-preview\" %1; "
      "else bash \"$HOME/my_ws/gongchuang_ros2/tools/preview.sh\" %1; fi").arg(action));
  }

  void logTerminal(const QByteArray &bytes) {
    if (terminalLog_.isOpen()) {
      terminalLog_.write(bytes);
      terminalLog_.flush();
    }
  }

  QComboBox *inputSource_{new QComboBox}, *mode_{new QComboBox};
  QComboBox *taskTeam_{new QComboBox};
  QPushButton *prepareTask_{new QPushButton("应用队伍")}, *startTask_{new QPushButton("启动任务")};
  QPushButton *resetTask_{new QPushButton("复位任务")};
  QString taskStage_{"preview"};
  QDoubleSpinBox *confidence_{new QDoubleSpinBox};
  QPushButton *connect_{new QPushButton("连接")}, *apply_{new QPushButton("应用置信度")};
  QToolButton *previewStart_{new QToolButton};
  QLabel *stageLabel_{new QLabel("阶段  —")};
  QLabel *noteLabel_{new QLabel};
  QLabel *serialLabel_{new QLabel("串口未打开")};
  QLabel *teamLabel_{new QLabel("—")}, *angleLabel_{new QLabel("—")};
  QPlainTextEdit *serialFrames_{new QPlainTextEdit};
  QComboBox *serialDirection_{new QComboBox}, *serialCommand_{new QComboBox}, *serialFormat_{new QComboBox};
  QPushButton *serialClear_{new QPushButton("清除")};
  QStringList serialLines_;
  QStringList renderedSerialLines_;
  qint64 serialSeq_{-1};
  QLabel *status_{new QLabel("未连接")};
  Terminal *term_{new Terminal};
  QNetworkAccessManager http_;
  SafetyTuning *safety_{};
  QPointer<QNetworkReply> statusReply_, setting_;
  QProcess ssh_, shell_, who_, collector_;
  QPointer<QInputDialog> passwordDialog_;
  QFile terminalLog_;
  QTimer poll_;
  QByteArray shellBuffer_;
  QByteArray shellDone_, sudoPrompt_;
  QByteArray collectorBuffer_;
  QString collectorPrompt_;
  bool pending_{false};
  bool serialTest_{false};
  bool collectorTest_{false};
  bool shellReady_{false};
  bool previewRequested_{false};
  QString target_, sshPath_, sshError_;
  const QStringList sshArgs_{"-o", "BatchMode=yes", "-o", "ConnectTimeout=5"};
  int localPort_{18080};
  bool active_{false}, online_{false}, hasDetector_{false}, videoAvailable_{false};
};

int main(int argc, char **argv) {
  QApplication app(argc, argv);
  app.setOrganizationName("Gongchuang");
  app.setApplicationName("GongchuangClient");
  app.setStyle("Fusion");
  QPalette light;
  light.setColor(QPalette::Window, Qt::white);
  light.setColor(QPalette::Base, Qt::white);
  light.setColor(QPalette::WindowText, QColor("#263548"));
  light.setColor(QPalette::Text, QColor("#263548"));
  light.setColor(QPalette::Button, Qt::white);
  light.setColor(QPalette::ButtonText, QColor("#263548"));
  app.setPalette(light);
  app.setStyleSheet(R"(
    #root { background: #ffffff; }
    QFrame#card { background: #ffffff; border: 1px solid #e3e7ee; border-radius: 12px; }
    QLabel { background: transparent; color: #1f2328; }
    QLabel#caption { color: #6b7480; font-weight: 600; }
    QLabel#status { color: #404b5d; }
    QLabel#stage { background: #e6efff; color: #14346b; border: 1px solid #afc7f2;
      border-radius: 8px; padding: 7px 10px; font-size: 17px; font-weight: 700; }
    QLabel#note { color: #7a4a00; background: #fff6e0; border: 1px solid #f0d9a8;
      border-radius: 8px; padding: 6px 10px; font-size: 15px; }
    QToolButton#testMenu { background: #e6efff; color: #14346b; border: 1px solid #afc7f2;
      border-radius: 8px; padding: 6px 10px; font-size: 15px; font-weight: 600; }
    QToolButton#testMenu:hover, QToolButton#testMenu:pressed { background: #ccdefd; }
    QToolButton#testMenu:disabled { background: #eef1f6; color: #536078; }
    QToolButton#testMenu::menu-indicator { image: none; width: 0px; }
    QMenu#testChoices { background: #ffffff; color: #172334; border: 1px solid #afbdd1; font-size: 15px; }
    QMenu#testChoices::item { padding: 8px 14px; }
    QMenu#testChoices::item:selected { background: #dbe8ff; color: #14346b; }
    QTabWidget#rightTabs::pane { border: 1px solid #d1d9e6; background: #ffffff; }
    QTabBar::tab { background: #edf1f7; color: #38465d; padding: 7px 13px; font-size: 15px; }
    QTabBar::tab:selected { background: #dbe8ff; color: #14346b; font-weight: 700; }
    QWidget#serialPage { background: #ffffff; }
    QWidget#serialPage QLabel { color: #36445a; font-size: 15px; }
    QWidget#serialPage QLabel#serialStatus { color: #14346b; font-size: 18px; font-weight: 700; padding-bottom: 7px; }
    QWidget#serialPage QLabel#serialValue { color: #172334; font-size: 17px; font-weight: 700; }
    QPushButton { background: #ffffff; border: 1px solid #d7dce4; border-radius: 8px; padding: 6px 14px; color: #1f2328; }
    QPushButton:hover { border-color: #2f6fed; color: #2f6fed; }
    QPushButton:pressed { background: #eef3ff; }
    QPushButton:disabled { color: #a8b0bb; border-color: #e7eaf0; }
    QPushButton#primary { background: #2f6fed; border: 1px solid #2f6fed; color: #ffffff; font-weight: 600; }
    QPushButton#primary:hover { background: #255fd6; border-color: #255fd6; color: #ffffff; }
    QPushButton#primary:disabled { background: #c9d6f4; border-color: #c9d6f4; }
    QComboBox, QSpinBox, QDoubleSpinBox, QLineEdit { background: #ffffff; border: 1px solid #d7dce4; border-radius: 8px; padding: 5px 8px; color: #1f2328; selection-background-color: #2f6fed; }
    QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus, QLineEdit:focus { border-color: #2f6fed; }
    QComboBox QAbstractItemView { background: #ffffff; color: #1f2328; border: 1px solid #d7dce4; selection-background-color: #2f6fed; selection-color: #ffffff; }
    QComboBox QAbstractItemView::item { color: #1f2328; padding: 4px 8px; }
    QComboBox QAbstractItemView::item:selected { background: #2f6fed; color: #ffffff; }
    QFrame#terminal { background: #ffffff; border: 1px solid #e3e7ee; border-radius: 12px; }
    QScrollArea#hsvControls { background: #ffffff; border: none; }
    QGroupBox { background: #ffffff; color: #263548; border: 1px solid #e3e7ee;
      border-radius: 8px; margin-top: 8px; padding-top: 4px; }
    QGroupBox::title { subcontrol-origin: margin; left: 9px; padding: 0 3px; }
    QPlainTextEdit#serialFrames { background: #ffffff; color: #18263a;
      border: 1px solid #c5d1e2; padding: 6px; font-size: 15px; }
    QPlainTextEdit#output { background: #ffffff; border: none; padding: 2px; color: #263548; selection-background-color: #2f6fed; }
    QPlainTextEdit#output QScrollBar:vertical, QPlainTextEdit#serialFrames QScrollBar:vertical {
      background: #e1e7ef; width: 12px; margin: 0; border-radius: 5px; }
    QPlainTextEdit#output QScrollBar::handle:vertical, QPlainTextEdit#serialFrames QScrollBar::handle:vertical {
      background: #8093ab; min-height: 24px; border-radius: 5px; }
    QPlainTextEdit#output QScrollBar::add-line:vertical, QPlainTextEdit#output QScrollBar::sub-line:vertical,
    QPlainTextEdit#serialFrames QScrollBar::add-line:vertical, QPlainTextEdit#serialFrames QScrollBar::sub-line:vertical { height: 0; }
    QPlainTextEdit#output QScrollBar::add-page:vertical, QPlainTextEdit#output QScrollBar::sub-page:vertical,
    QPlainTextEdit#serialFrames QScrollBar::add-page:vertical, QPlainTextEdit#serialFrames QScrollBar::sub-page:vertical { background: transparent; }
    QSplitter::handle { background: transparent; }
    QToolTip { background: #ffffff; color: #1f2328; border: 1px solid #d7dce4; }
  )");
  Client client;
  const auto available = QGuiApplication::primaryScreen()->availableGeometry();
  client.resize(qMin(1220, int(available.width() * 0.96)), qMin(760, int(available.height() * 0.92)));
  client.show();
  return app.exec();
}
