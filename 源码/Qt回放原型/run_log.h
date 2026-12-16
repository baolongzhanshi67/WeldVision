#pragma once
#include <QtWidgets>
#include <deque>

enum class Severity { Info, Warning, Error };

class RunLog : public QWidget
{
public:
    RunLog();
    void add(const QString &module, QString text, Severity severity = Severity::Info);
private:
    struct Line { QString message; Severity severity; };
    bool matches(const Line &line) const;
    void refresh();
    void append(const Line &line);
    std::deque<Line> history;
    QPlainTextEdit view;
    QComboBox filter;
    QLineEdit search;
    QCheckBox follow;
    QLabel saved, recent;
    QString directory;
};
