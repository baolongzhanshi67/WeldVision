#include "run_log.h"

RunLog::RunLog()
{
    directory = QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation) + "/logs";
    auto *box = new QVBoxLayout(this);
    box->setContentsMargins(0,0,0,0);
    box->setSpacing(5);
    auto *bar = new QHBoxLayout;
    auto *title = new QLabel("运行日志");
    title->setObjectName("section");
    bar->addWidget(title);
    auto *toggle = new QPushButton;
    toggle->setObjectName("toggleLog");
    toggle->setCheckable(true);
    bar->addWidget(toggle);
    recent.setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Preferred);
    recent.setTextFormat(Qt::PlainText);
    bar->addWidget(&recent,2);
    filter.addItems({"全部级别", "警告和错误", "仅错误"});
    filter.setObjectName("logFilter");
    bar->addWidget(&filter);
    search.setPlaceholderText("查找模块、帧号或错误码");
    search.setClearButtonEnabled(true);
    search.setObjectName("logSearch");
    bar->addWidget(&search,1);
    follow.setText("自动滚动");
    follow.setChecked(true);
    bar->addWidget(&follow);
    auto *copy = new QPushButton("复制日志");
    auto *open = new QPushButton("打开日志目录");
    saved.setToolTip(QDir::toNativeSeparators(directory));
    bar->addWidget(&saved);
    bar->addWidget(copy);
    bar->addWidget(open);
    box->addLayout(bar);
    view.setObjectName("runLog");
    view.setReadOnly(true);
    view.setMaximumBlockCount(2000);
    view.setCenterOnScroll(false);
    view.setMinimumHeight(52);
    view.setStyleSheet("background:#142c3c;color:#dfeff6;border:none;padding:4px;font:13px 'Microsoft YaHei UI'");
    box->addWidget(&view);
    const auto expand = [this,toggle,open,copy](bool expanded) {
        toggle->setText(expanded ? "收起日志" : "展开日志");
        for (QWidget *widget : QList<QWidget*>{&view,&filter,&search,&follow,&saved,copy,open})
            widget->setVisible(expanded);
        recent.setVisible(!expanded);
        setMaximumHeight(expanded ? QWIDGETSIZE_MAX : 36);
        if (auto *splitter = qobject_cast<QSplitter*>(parentWidget()))
            splitter->setSizes({splitter->height()-(expanded ? 155 : 36),expanded ? 155 : 36});
    };
    connect(toggle,&QPushButton::toggled,this,expand);
    expand(false);
    connect(&filter,&QComboBox::currentIndexChanged,this,[this]{ refresh(); });
    connect(&search,&QLineEdit::textChanged,this,[this]{ refresh(); });
    connect(&follow,&QCheckBox::toggled,this,[this](bool on){
        if (on) view.verticalScrollBar()->setValue(view.verticalScrollBar()->maximum());
    });
    connect(copy,&QPushButton::clicked,this,[this]{ QApplication::clipboard()->setText(view.toPlainText()); });
    connect(open,&QPushButton::clicked,this,[this]{
        if (!QDesktopServices::openUrl(QUrl::fromLocalFile(directory)))
            add("日志", "无法打开目录 " + directory, Severity::Error);
    });
}

bool RunLog::matches(const Line &line) const
{
    return int(line.severity) >= filter.currentIndex() && line.message.contains(search.text().trimmed(),Qt::CaseInsensitive);
}

void RunLog::append(const Line &line)
{
    if (!matches(line))
        return;
    const int before = view.verticalScrollBar()->value();
    const char *color = line.severity == Severity::Error ? "#ff9999" :
                        line.severity == Severity::Warning ? "#ffcd72" : "#dfeff6";
    view.appendHtml(QString("<span style='color:%1'>%2</span>").arg(color, line.message.toHtmlEscaped()));
    view.verticalScrollBar()->setValue(follow.isChecked() ? view.verticalScrollBar()->maximum() : before);
}

void RunLog::refresh()
{
    view.clear();
    for (const auto &item : history)
        append(item);
}

void RunLog::add(const QString &module, QString text, Severity severity)
{
    if (QThread::currentThread() != thread()) {
        QMetaObject::invokeMethod(this, [this,module,text,severity]{ add(module,text,severity); }, Qt::QueuedConnection);
        return;
    }
    const auto now = QDateTime::currentDateTime();
    const QString level = severity == Severity::Error ? "错误" : severity == Severity::Warning ? "警告" : "信息";
    text.replace('\n',' ').replace('\r',' ');
    Line line{QString("[%1] [%2] [%3] %4").arg(now.toString("HH:mm:ss.zzz"),level,module,text), severity};
    recent.setText(line.message);
    recent.setToolTip(line.message);
    recent.setStyleSheet(severity == Severity::Error ? "color:#a92d25" :
                         severity == Severity::Warning ? "color:#99510e" : "color:#31576a");
    history.push_back(line);
    if (history.size() > 2000) {
        // Evict in batches to keep filtered views in sync without redrawing on every frame.
        history.erase(history.begin(),history.begin()+200);
        refresh();
    } else {
        append(line);
    }
    QFile file(QDir(directory).filePath(now.toString("yyyy-MM-dd") + ".log"));
    const auto bytes = (line.message + '\n').toUtf8();
    if (!QDir().mkpath(directory) || !file.open(QIODevice::WriteOnly | QIODevice::Append)
        || file.write(bytes) != bytes.size() || !file.flush())
        saved.setText("日志写入失败");
    else if (saved.text().isEmpty())
        saved.setText("本机存档");
}
