// Minimal read-only ini reader for the driver's configuration file. The panel only needs it to
// show initial widget values for settings the driver does not report in its Status block.
#pragma once
#include <QFile>
#include <QHash>
#include <QString>
#include <QStringList>

class IniReader {
public:
	// Returns false if the file cannot be read; previously loaded values are dropped either way.
	bool load(const QString& path) {
		values_.clear();
		QFile file(path);
		if (!file.open(QIODevice::ReadOnly)) return false;
		QString section;
		const QStringList lines = QString::fromUtf8(file.readAll()).split(QLatin1Char('\n'));
		for (QString line : lines) {
			line = line.trimmed();
			if (line.startsWith(QChar(0xFEFF))) line = line.mid(1).trimmed(); // UTF-8 BOM
			if (line.isEmpty() || line.startsWith(QLatin1Char(';')) || line.startsWith(QLatin1Char('#'))) continue;
			if (line.startsWith(QLatin1Char('['))) {
				const qsizetype end = line.indexOf(QLatin1Char(']'));
				if (end > 0) section = line.mid(1, end - 1).trimmed().toLower();
				continue;
			}
			const qsizetype eq = line.indexOf(QLatin1Char('='));
			if (eq <= 0) continue;
			QString value = line.mid(eq + 1);
			// Inline comment: " ;" or " #" after the value.
			for (qsizetype i = 1; i < value.size(); ++i) {
				if ((value[i] == QLatin1Char(';') || value[i] == QLatin1Char('#')) && value[i - 1].isSpace()) {
					value.truncate(i);
					break;
				}
			}
			value = value.trimmed();
			if (value.size() >= 2 && value.startsWith(QLatin1Char('"')) && value.endsWith(QLatin1Char('"')))
				value = value.mid(1, value.size() - 2);
			values_.insert(section + QLatin1Char('.') + line.left(eq).trimmed().toLower(), value);
		}
		return true;
	}

	bool contains(const QString& sectionDotKey) const { return values_.contains(sectionDotKey); }
	QString value(const QString& sectionDotKey) const { return values_.value(sectionDotKey); }

private:
	QHash<QString, QString> values_; // "section.key" -> raw value
};
